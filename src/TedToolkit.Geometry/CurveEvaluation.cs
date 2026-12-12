// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded output contract of curve.rs and curve/curve/p2.rs::evaluate.

namespace TedToolkit.Geometry;

/// <summary>Evaluates spatial curves with SolidCore's derivative output limits.</summary>
public static class CurveEvaluation
{
    /// <summary>The highest derivative order accepted by this entry point.</summary>
    public const int MaximumDerivativeOrder = 64;

    /// <summary>Returns the position and writes consecutive derivatives starting at first order.</summary>
    /// <param name="curve">The spatial curve to evaluate.</param>
    /// <param name="parameter">A finite parameter accepted by the curve.</param>
    /// <param name="derivatives">The destination, whose length determines the requested order.</param>
    /// <param name="side">The side to use at an interior join.</param>
    /// <returns>The evaluated position. An empty destination requests only the position.</returns>
    /// <remarks>
    /// Lines fill orders above one with zero. Hermite, offset and curve-on-surface evaluations fill orders above
    /// three with zero. For offset and curve-on-surface evaluations these slots are native output padding.
    /// B-splines accept up to order five and spline isocurves accept up to order four.
    /// At order zero an ordinary B-spline uses the span starting at an interior knot.
    /// Curve-on-surface evaluation takes the curve parameter in the UV spline's managed active interval.
    /// It uses the requested side for both surface axes and clips to the full knot domain of the support
    /// while keeping the raw UV rates. At order zero the UV spline uses the span starting at an interior knot.
    /// The supported surface path uses terminal spans retained by the native knot search.
    /// Curve-in-volume evaluation accepts Hermite and clamped Cartesian spline sources in their managed
    /// active intervals. It lifts requested derivatives through order three and pads later slots with zero.
    /// A spline derivative requires a terminal span retained by the native knot search.
    /// Parallel, perspective and rotation projections forward the requested order to a supported source
    /// and project each returned derivative as a displacement. For perspective projection, the base of
    /// each displacement is the projected position.
    /// The destination changes only on success.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameter, side or requested order is invalid.</exception>
    /// <exception cref="ArithmeticException">The curve does not yield finite geometry at the parameter.</exception>
    /// <exception cref="NotSupportedException">The curve representation is unsupported or cannot supply a required derivative.</exception>
    public static Point3d EvaluateDerivatives(ICurve3d curve, double parameter, Span<Vector3d> derivatives,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var order = derivatives.Length;
        if (order > MaximumDerivativeOrder)
            throw new ArgumentOutOfRangeException(nameof(derivatives), order, "Curve derivative order exceeds 64.");
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));

        var computedOrder = curve switch
        {
            Line3d or LineSegment3d => Math.Min(order, 1),
            HermiteCurve3d or OffsetCurve3d or CurveOnSurface or CurveInVolume3d => Math.Min(order, 3),
            BSplineCurve or HomogeneousBSplineCurve when order > 5 =>
                throw new ArgumentOutOfRangeException(nameof(derivatives), order, "B-spline derivative order exceeds five."),
            SurfaceIsoCurve3d when order > 4 =>
                throw new ArgumentOutOfRangeException(nameof(derivatives), order, "Spline isocurve derivative order exceeds four."),
            BSplineCurve or HomogeneousBSplineCurve or SurfaceIsoCurve3d or ProjectedCurve3d => order,
            _ => throw new NotSupportedException("The curve representation is unsupported by this evaluation entry point."),
        };
        Span<Vector3d> temporary = stackalloc Vector3d[computedOrder];
        var point = Read(curve, parameter, temporary, side);
        if (!point.IsFinite)
            throw new ArithmeticException("The curve position exceeds the finite coordinate range.");
        foreach (var derivative in temporary)
            if (!derivative.IsFinite)
                throw new ArithmeticException("A curve derivative exceeds the finite coordinate range.");
        temporary.CopyTo(derivatives);
        derivatives[computedOrder..].Clear();
        return point;
    }

    private static Point3d Read(ICurve3d curve, double parameter, Span<Vector3d> derivatives, SplineKnotSide side)
    {
        // Native Evaluate keeps its requested surface side even at order zero.
        if (curve is CurveOnSurface trace)
            return trace.EvaluateNativeDerivatives(parameter, derivatives, side);
        if (curve is CurveInVolume3d embedded)
            return embedded.EvaluateBoundedDerivatives(parameter, derivatives, side);
        if (curve is ProjectedCurve3d projected)
            return ReadProjection(projected, parameter, derivatives, side);
        if (derivatives.IsEmpty)
            return curve.Evaluate(parameter,
                curve is BSplineCurve or HomogeneousBSplineCurve ? SplineKnotSide.Right : side);
        return curve switch
        {
            HermiteCurve3d hermite => hermite.EvaluateDerivatives(parameter, derivatives, side),
            OffsetCurve3d offset => offset.EvaluateDerivatives(parameter, derivatives, side),
            BSplineCurve spline => spline.EvaluateDerivatives(parameter, derivatives, side),
            HomogeneousBSplineCurve homogeneous => homogeneous.EvaluateDerivatives(parameter, derivatives, side),
            SurfaceIsoCurve3d iso => iso.EvaluateDerivatives(parameter, derivatives, side),
            Line3d or LineSegment3d => ReadLine(curve.EvaluateJet(parameter, side), derivatives),
            _ => throw new NotSupportedException("The curve representation is unsupported by this evaluation entry point."),
        };
    }

    private static Point3d ReadProjection(ProjectedCurve3d curve, double parameter, Span<Vector3d> derivatives,
        SplineKnotSide side)
    {
        var projection = curve.Projection;
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Oblique)
            throw new NotSupportedException("The native projected-curve evaluator does not support a distinct projection direction.");

        // ProjectedCurve::evaluate uses the stored parallel axis and the projected perspective base.
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Parallel)
            projection = PlaneProjection3d.StoredParallel(projection.Origin, projection.Axis);
        var source = EvaluateDerivatives(curve.SourceCurve, parameter, derivatives, side);
        var point = projection.ProjectPointCore(source);
        for (var i = 0; i < derivatives.Length; i++)
            derivatives[i] = projection.ProjectVectorCore(point, derivatives[i]);
        return point;
    }

    private static Point3d ReadLine(CurveDerivatives3d jet, Span<Vector3d> derivative)
    {
        derivative[0] = jet.FirstDerivative;
        return jet.Position;
    }
}
