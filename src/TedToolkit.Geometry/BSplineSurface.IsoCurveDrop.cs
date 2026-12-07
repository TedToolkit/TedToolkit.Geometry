// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::DropIsoCurve in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Tests whether a spatial curve drops to an affine isoparametric trace starting at a supplied UV point.</summary>
    /// <param name="curve">The spatial curve to project.</param>
    /// <param name="startParameters">The UV parameters corresponding to the start of the requested curve interval.</param>
    /// <param name="tolerance">The positive, finite model-space tolerance for the sampled normal-line deviation.</param>
    /// <param name="drop">The straight UV trace and its sampled distances, or the default value if no trace qualifies.</param>
    /// <param name="interval">A positive-length source subinterval, or null for the natural interval.</param>
    /// <param name="surfaceDomain">The positive-area UV rectangle, or null for the active surface domain.</param>
    /// <returns>Whether the sampled projection fits a straight UV trace with a constant U or V coordinate.</returns>
    /// <remarks>
    /// The initial spatial tangent selects the direction and scale of the UV line.
    /// The returned trace retains the source parameterization and the specified seam representative.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, interval, UV rectangle, or start point is invalid.</exception>
    /// <exception cref="ArithmeticException">A position, derivative, or sampled distance exceeds double precision.</exception>
    public bool TryDropIsoCurve(ICurve3d curve, Point2d startParameters, double tolerance, out SurfaceCurveDrop drop,
        ParameterInterval? interval = null, Bounds2d? surfaceDomain = null)
    {
        var (range, bounds) = ValidateCurveDrop(curve, tolerance, interval, surfaceDomain);
        if (!bounds.Contains(startParameters))
            throw new ArgumentOutOfRangeException(nameof(startParameters));
        drop = default;

        var tangent = curve.EvaluateJet(range.Min, SplineKnotSide.Right).FirstDerivative;
        if (tangent.Length < SurfaceEffectiveZero)
            tangent = curve.EvaluateJet(double.Lerp(range.Min, range.Max, 1e-6), SplineKnotSide.Right).FirstDerivative;
        if (tangent.Length < SurfaceEffectiveZero)
            tangent = curve.EvaluateJet(double.Lerp(range.Min, range.Max, 1e-3), SplineKnotSide.Right).FirstDerivative;
        var speed = tangent.Length;
        if (speed < SurfaceEffectiveZero || !tangent.TryNormalizeDirection(out var direction))
            return false;
        if (!double.IsFinite(speed))
            throw new ArithmeticException("The source tangent length exceeds double precision.");

        var minimumAlignment = Math.Cos(Math.PI / 180);
        for (var i = 0; i < 4; i++)
        {
            var sideU = i < 2 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var sideV = i is 0 or 3 ? SplineKnotSide.Left : SplineKnotSide.Right;
            if (!TryEvaluateNormal(startParameters.X, startParameters.Y, out var normal, sideU, sideV))
                continue;
            var projected = direction.Subtract(normal.Scale(direction.Dot(normal)));
            if (projected.Length < SurfaceEffectiveZero || !projected.TryNormalizeDirection(out var projectedDirection))
                continue;

            var (_, du, dv) = EvaluateWithDerivatives(startParameters.X, startParameters.Y, sideU, sideV);
            var alignmentU = Alignment(du, projectedDirection);
            var alongU = Math.Abs(alignmentU) >= minimumAlignment;
            var partial = alongU ? du : dv;
            var alignment = alongU ? alignmentU : Alignment(dv, projectedDirection);
            if (Math.Abs(alignment) < minimumAlignment)
                continue;

            var length = ScaledNumber.From(speed).Multiply(ScaledNumber.From(range.Length))
                .Divide(ScaledNumber.From(partial.Length)).ToDouble();
            var step = Math.CopySign(length, alignment);
            var end = alongU ? new Point2d(bounds.U.Clamp(startParameters.X + step), startParameters.Y) :
                new Point2d(startParameters.X, bounds.V.Clamp(startParameters.Y + step));
            if (end != startParameters && TryVerifyIsoCurveDrop(curve, range, bounds, startParameters, end, tolerance, out drop))
                return true;
        }

        return false;

        static double Alignment(Vector3d partial, Vector3d projected) =>
            partial.Length >= SurfaceEffectiveZero && partial.TryNormalizeDirection(out var unit) ? unit.Dot(projected) : 0;
    }

    private bool TryVerifyIsoCurveDrop(ICurve3d curve, ParameterInterval range, Bounds2d bounds, Point2d start,
        Point2d end, double tolerance, out SurfaceCurveDrop drop)
    {
        drop = default;
        var maximumDistance = 0d;
        var maximumDeviation = 0d;
        var spline = curve as BSplineCurve;
        var sampleCount = spline is null ? 32 : Math.Max(8, spline.Knots.Length);
        for (var i = 0; i <= sampleCount; i++)
            if (!CheckSample(double.Lerp(range.Min, range.Max, (double)i / sampleCount),
                    i == sampleCount ? SplineKnotSide.Left : SplineKnotSide.Right))
                return false;
        if (spline is not null)
        {
            var previous = range.Min;
            foreach (var knot in spline.Knots)
            {
                if (knot <= previous || knot >= range.Max)
                    continue;
                if (!CheckSample(knot, SplineKnotSide.Right) ||
                    spline.HasPointQueryBreak(knot) && !CheckSample(knot, SplineKnotSide.Left))
                    return false;
                previous = knot;
            }
        }

        var parameterCurve = BSplineCurve.FromControlNet(1, [new(start.X, start.Y, 0), new(end.X, end.Y, 0)],
            [range.Min, range.Min, range.Max, range.Max]);
        drop = new(new CurveOnSurface(this, parameterCurve, bounds), maximumDistance, maximumDeviation);
        return true;

        bool CheckSample(double parameter, SplineKnotSide side)
        {
            var fraction = (parameter - range.Min) / range.Length;
            var u = bounds.U.Clamp(double.Lerp(start.X, end.X, fraction));
            var v = bounds.V.Clamp(double.Lerp(start.Y, end.Y, fraction));
            if (!TryEvaluateNormal(u, v, out var normal))
                return false;
            var offset = curve.Evaluate(parameter, side).OffsetFrom(Evaluate(u, v));
            var distance = offset.Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The surface curve drop distance exceeds double precision.");
            var deviation = offset.Cross(normal).Length;
            if (!(deviation <= tolerance))
                return false;
            maximumDistance = Math.Max(maximumDistance, distance);
            maximumDeviation = Math.Max(maximumDeviation, deviation);
            return true;
        }
    }
}
