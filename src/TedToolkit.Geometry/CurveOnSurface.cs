// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::EvaluatePoint, EvaluateUVPoint, and Evaluate in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents the composition of a UV spline with a tensor-product surface.</summary>
public sealed partial class CurveOnSurface : ICurve3d
{
    private readonly IReadOnlyDictionary<double, (double? U, double? V)>? _crossings;
    private readonly bool _continueEndSpans;
    private readonly bool _useStoredUv;

    /// <summary>Creates a curve with the parameterization of the supplied UV spline.</summary>
    /// <param name="surface">The source surface.</param>
    /// <param name="parameterCurve">The spline whose X and Y coordinates are U and V. The Z coordinate is ignored.</param>
    /// <param name="surfaceDomain">The rectangle to clamp mapped UV coordinates to, or null to use the active surface domain.</param>
    /// <exception cref="ArgumentNullException">The surface or parameter curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid, outside the active surface domain, or has zero area.</exception>
    public CurveOnSurface(BSplineSurface surface, BSplineCurve parameterCurve, Bounds2d? surfaceDomain = null)
        : this(surface, parameterCurve, surfaceDomain, continueEndSpans: false)
    {
    }

    internal CurveOnSurface(BSplineSurface surface, BSplineCurve parameterCurve, Bounds2d? surfaceDomain,
        bool continueEndSpans, bool useStoredUv = false)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(parameterCurve);
        var bounds = (continueEndSpans || useStoredUv) && surfaceDomain is { } extended
            ? extended : surface.ValidateActiveDomain(surfaceDomain, nameof(surfaceDomain));
        if (!(bounds.Width > 0 && bounds.Height > 0))
            throw new ArgumentOutOfRangeException(nameof(surfaceDomain));
        Surface = surface;
        ParameterCurve = BSplineSurface.ProjectToUvPlane(parameterCurve);
        SurfaceDomain = bounds;
        _continueEndSpans = continueEndSpans;
        _useStoredUv = useStoredUv;
    }

    internal CurveOnSurface(BSplineSurface surface, BSplineCurve parameterCurve, Bounds2d bounds,
        IReadOnlyDictionary<double, (double? U, double? V)> crossings)
        : this(surface, parameterCurve, bounds) => _crossings = crossings;

    /// <summary>Gets the surface used to map UV coordinates into model space.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the UV spline stored in the XY plane.</summary>
    public BSplineCurve ParameterCurve { get; }

    /// <summary>Gets the authored UV rectangle. Legacy database curves use it as stored metadata.</summary>
    public Bounds2d SurfaceDomain { get; }

    internal bool UsesStoredUv => _useStoredUv;
    internal bool ContinuesEndSpans => _continueEndSpans;

    /// <inheritdoc />
    public double DomainStart => ParameterCurve.DomainStart;

    /// <inheritdoc />
    public double DomainEnd => ParameterCurve.DomainEnd;

    /// <summary>Evaluates the unclamped UV coordinates supplied by the parameter curve.</summary>
    /// <param name="parameter">A finite parameter in the closed curve domain.</param>
    /// <param name="side">The limit at an interior curve knot. An endpoint uses its in-domain span.</param>
    /// <returns>The point in UV space before clamping to <see cref="SurfaceDomain"/>.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the domain or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">The UV coordinates exceed the finite range.</exception>
    public Point2d EvaluateUv(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = ParameterCurve.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    /// <summary>Evaluates the model-space position at the requested curve parameter.</summary>
    /// <param name="parameter">A finite parameter in the closed curve domain.</param>
    /// <param name="side">The limit at an interior curve knot. An endpoint uses its in-domain span.</param>
    /// <returns>The mapped surface point. Managed traces clamp to <see cref="SurfaceDomain"/> and imported legacy traces use their stored UV coordinates.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the domain or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">The UV or model-space position exceeds the finite range.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = SnapCrossing(parameter, EvaluateUv(parameter, side));
        if (_useStoredUv)
            return Surface.EvaluateContinuedEndSpans(point.X, point.Y, 0, [], SplineKnotSide.Right, SplineKnotSide.Right);
        var u = Math.Clamp(point.X, SurfaceDomain.Min.X, SurfaceDomain.Max.X);
        var v = Math.Clamp(point.Y, SurfaceDomain.Min.Y, SurfaceDomain.Max.Y);
        return _continueEndSpans
            ? Surface.EvaluateContinuedEndSpans(u, v, 0, [], SplineKnotSide.Right, SplineKnotSide.Right)
            : Surface.Evaluate(u, v);
    }

    /// <summary>Evaluates the mapped position and its first derivative with respect to the curve parameter.</summary>
    /// <param name="parameter">A finite parameter in the closed curve domain.</param>
    /// <param name="side">The approach along the UV curve. An endpoint uses its in-domain span.</param>
    /// <returns>The point and its unnormalized derivative.</returns>
    /// <remarks>Managed traces use the approached knot span, with zero UV rate on the clamped side.
    /// Imported legacy traces use the requested side for both surface axes and retain the stored UV rates.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the domain or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">The position or derivative exceeds the finite range.</exception>
    public (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        EvaluateFirstAtLimit(parameter, side, default);

    private (Point3d Point, Vector3d Derivative) EvaluateFirstAtLimit(double parameter, SplineKnotSide side, BreakLimit limit)
    {
        if (_useStoredUv)
        {
            var jet = EvaluateJetAtLimit(parameter, side, limit, order: 1);
            return (jet.Position, jet.FirstDerivative);
        }
        side = InteriorSide(parameter, side);
        var (point, derivative) = ParameterCurve.EvaluateWithDerivative(parameter, side);
        var uv = SnapCrossing(parameter, new(point.X, point.Y));
        var u = MapAxis(limit.U.Knot ?? uv.X, derivative.X, 0, 0, SurfaceDomain.Min.X, SurfaceDomain.Max.X, side, limit.U.Approach);
        var v = MapAxis(limit.V.Knot ?? uv.Y, derivative.Y, 0, 0, SurfaceDomain.Min.Y, SurfaceDomain.Max.Y, side, limit.V.Approach);
        var (result, du, dv) = _continueEndSpans
            ? CertifiedSplinePartials.ContinueBoundary(new(Surface), new(u.Parameter, v.Parameter), true, u.Side, v.Side)
            : Surface.EvaluateWithDerivatives(u.Parameter, v.Parameter, u.Side, v.Side);
        return (result, ToFinite(Term(du, ScaledNumber.From(u.First)).Add(Term(dv, ScaledNumber.From(v.First)))));
    }

    /// <summary>Evaluates the position and first three derivatives with respect to the curve parameter.</summary>
    /// <param name="parameter">A finite parameter in the closed curve domain.</param>
    /// <param name="side">The approach along the UV curve. An endpoint uses its in-domain span.</param>
    /// <returns>The mapped position and its one-sided derivatives.</returns>
    /// <remarks>
    /// At a surface knot, U and V each use the side approached by the UV curve.
    /// A coordinate clamped to the surface rectangle has zero derivatives on the clamped side.
    /// Imported legacy traces use the requested side for both surface axes and retain the stored UV rates.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the domain or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">The position or derivative exceeds the finite range.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        EvaluateJetAtLimit(parameter, side, default);

    private CurveDerivatives3d EvaluateJetAtLimit(double parameter, SplineKnotSide side, BreakLimit limit, int order = 3)
    {
        var curveSide = InteriorSide(parameter, side);
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        var point = ParameterCurve.EvaluateDerivatives(parameter, derivatives[..order], curveSide);
        var uv = SnapCrossing(parameter, new(point.X, point.Y));
        var secondUv = order >= 2 ? derivatives[1] : default;
        var thirdUv = order == 3 ? derivatives[2] : default;
        var u = _useStoredUv
            ? new AxisJet(Math.Clamp(uv.X, Surface.DomainU.Start, Surface.DomainU.End), side, derivatives[0].X, secondUv.X, thirdUv.X)
            : MapAxis(limit.U.Knot ?? uv.X, derivatives[0].X, secondUv.X, thirdUv.X,
                SurfaceDomain.Min.X, SurfaceDomain.Max.X, curveSide, limit.U.Approach);
        var v = _useStoredUv
            ? new AxisJet(Math.Clamp(uv.Y, Surface.DomainV.Start, Surface.DomainV.End), side, derivatives[0].Y, secondUv.Y, thirdUv.Y)
            : MapAxis(limit.V.Knot ?? uv.Y, derivatives[0].Y, secondUv.Y, thirdUv.Y,
                SurfaceDomain.Min.Y, SurfaceDomain.Max.Y, curveSide, limit.V.Approach);
        Span<Vector3d> partials = stackalloc Vector3d[9];
        var result = _continueEndSpans || _useStoredUv
            ? Surface.EvaluateContinuedEndSpans(u.Parameter, v.Parameter, order, partials, u.Side, v.Side)
            : Surface.EvaluateDerivatives(u.Parameter, v.Parameter, order, partials, u.Side, v.Side);
        return ComposeSurfaceJet(result, order, partials, u, v);
    }

    internal static CurveDerivatives3d ComposeSurfaceJet(Point3d result, int order, ReadOnlySpan<Vector3d> partials,
        AxisJet u, AxisJet v)
    {
        var du = partials[order];
        var dv = partials[0];
        var u1 = ScaledNumber.From(u.First);
        var v1 = ScaledNumber.From(v.First);
        var first = Term(du, u1).Add(Term(dv, v1));
        if (order == 1)
            return new(result, ToFinite(first), default);

        var duu = partials[order == 3 ? 6 : 4];
        var duv = partials[order + 1];
        var dvv = partials[1];
        var u2 = ScaledNumber.From(u.Second);
        var v2 = ScaledNumber.From(v.Second);
        var uSquared = u1.Multiply(u1);
        var vSquared = v1.Multiply(v1);
        var three = ScaledNumber.From(3);
        var second = Term(du, u2).Add(Term(dv, v2)).Add(Term(duu, uSquared))
            .Add(Term(duv, ScaledNumber.From(2).Multiply(u1).Multiply(v1))).Add(Term(dvv, vSquared));
        if (order == 2)
            return new(result, ToFinite(first), ToFinite(second));

        var third = Term(du, ScaledNumber.From(u.Third)).Add(Term(dv, ScaledNumber.From(v.Third)))
            .Add(Term(duu, three.Multiply(u1).Multiply(u2)))
            .Add(Term(duv, three.Multiply(u2.Multiply(v1).Add(u1.Multiply(v2)))))
            .Add(Term(dvv, three.Multiply(v1).Multiply(v2)))
            .Add(Term(partials[8], uSquared.Multiply(u1))).Add(Term(partials[7], three.Multiply(uSquared).Multiply(v1)))
            .Add(Term(partials[5], three.Multiply(u1).Multiply(vSquared))).Add(Term(partials[2], vSquared.Multiply(v1)));
        return new(result, ToFinite(first), ToFinite(second), ToFinite(third));
    }

    private static ScaledVector3d Term(Vector3d partial, ScaledNumber factor) => ScaledVector3d.From(partial).Scale(factor);

    private static Vector3d ToFinite(ScaledVector3d value)
    {
        var result = value.ToVector();
        if (!result.IsFinite)
            throw new ArithmeticException("The curve-on-surface derivative exceeds the finite coordinate range.");
        return result;
    }

    internal static AxisJet MapAxis(double position, double first, double second, double third,
        double minimum, double maximum, SplineKnotSide curveSide, CurvePlaneSide? approach = null)
    {
        // Odd Taylor terms reverse sign for a backward approach. Even terms keep it.
        var sign = curveSide == SplineKnotSide.Left ? -1 : 1;
        var direction = (double?)approach ?? (first != 0 ? sign * first : second != 0 ? second : sign * third);
        var parameter = Math.Clamp(position, minimum, maximum);
        var side = direction == 0 ? curveSide : direction < 0 ? SplineKnotSide.Left : SplineKnotSide.Right;
        if (approach == CurvePlaneSide.Coplanar || position != parameter || (parameter == minimum && direction < 0) ||
            (parameter == maximum && direction > 0))
            return new(parameter, side, 0, 0, 0);
        return new(parameter, side, first, second, third);
    }

    private SplineKnotSide InteriorSide(double parameter, SplineKnotSide side)
    {
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        return parameter == DomainStart ? SplineKnotSide.Right : parameter == DomainEnd ? SplineKnotSide.Left : side;
    }

    private Point2d SnapCrossing(double parameter, Point2d point) =>
        _crossings is not null && _crossings.TryGetValue(parameter, out var knot)
            ? new(knot.U ?? point.X, knot.V ?? point.Y) : point;

    internal readonly record struct AxisJet(double Parameter, SplineKnotSide Side, double First, double Second, double Third);
}
