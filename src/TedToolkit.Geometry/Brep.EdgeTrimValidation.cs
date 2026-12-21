// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edge-use tests 6, 7, 11, 25 and 26 in topology/brep/validation/assert_valid/edge.rs
// and the control-polygon test in nurbs/b_spline_curve/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents measurements and parameter-range findings on an authored edge trim.</summary>
[Flags]
public enum BrepEdgeTrimIssues
{
    /// <summary>The requested measurements found no issue.</summary>
    None = 0,
    /// <summary>The occurrence has no stored parameter curve.</summary>
    MissingTrim = 1,
    /// <summary>The parameter curve uses a different interval than the edge.</summary>
    Retimed = 2,
    /// <summary>The trim interval extends beyond the spatial curve's natural interval.</summary>
    OutsideSpatialCurveDomain = 4,
    /// <summary>The trim control polygon has a step of at least ninety percent of a closed surface period.</summary>
    PeriodicJump = 8,
    /// <summary>The sampled spatial lift of the trim is shorter than the edge tolerance.</summary>
    ShorterThanTolerance = 16,
    /// <summary>The trim polygon or its lift could not be evaluated.</summary>
    Unmeasured = 32,
    /// <summary>The trim control polygon turns to follow a singular side.</summary>
    PoleTurn = 64,
    /// <summary>The trim has an interior break, stationary tangent, or a kink on its support.</summary>
    IrregularSplineKnot = 128,
    /// <summary>The trim has an interior UV speed minimum below its regularity threshold.</summary>
    LowSplineSpeed = 256,
    /// <summary>The trim measured in its support's metric has an uncleared radius below the regularity threshold.</summary>
    SmallCurvatureRadius = 512,
    /// <summary>A trim span has coincident controls in its support's metric.</summary>
    CoincidentSplineControls = 1024,
    /// <summary>The UV curve's owner identity differs from the edge use that stores it.</summary>
    OwnerMismatch = 2048,
    /// <summary>The first two stored UV spline controls coincide within the effective zero and the start has no zero-speed exemption.</summary>
    StartCoincidentSplineControls = 4096,
    /// <summary>The last two stored UV spline controls coincide within the effective zero and the end has no zero-speed exemption.</summary>
    EndCoincidentSplineControls = 8192,
}

/// <summary>Represents the findings and available spatial length of an edge trim.</summary>
/// <param name="Issues">The combined findings.</param>
/// <param name="ApproximateLiftLength">The five-chord length of the trim lifted onto the support, in model units.</param>
public readonly record struct BrepEdgeTrimCheck(BrepEdgeTrimIssues Issues, double? ApproximateLiftLength = null)
{
    /// <summary>Gets the zero-based control index of the first turn near a pole, when reported.</summary>
    public int? PoleTurnControlIndex { get; init; }
    /// <summary>Gets the first finding at an interior knot of the authored trim.</summary>
    public BSplineKnotIssue? KnotIssue { get; init; }
    /// <summary>Gets the first low-speed witness in the trim's UV parameterization.</summary>
    public BSplineLowSpeedIssue? LowSpeedIssue { get; init; }
    /// <summary>Gets the below-threshold radius in the support's metric when the trim could not be cleared.</summary>
    public BSplineSmallRadiusIssue? SmallRadiusIssue { get; init; }
    /// <summary>Gets the first span with coincident controls, when found.</summary>
    public ParameterInterval? CoincidentControlSpan { get; init; }
}

public sealed partial class Brep
{
    /// <summary>Checks an authored UV trim's owner, range, periodic jumps, turns near a pole and spatial lift length.</summary>
    /// <param name="edgeUse">The spatial edge occurrence in natural face-loop order.</param>
    /// <param name="cancellationToken">Cancels the control and length scans.</param>
    /// <returns>The findings and the spatial lift length if measured.</returns>
    /// <remarks>Interval findings describe compatibility with the spatial curve's parameterization. A retimed
    /// trim can still be used by normalized C# edge queries. The spatial lift is sampled in the trim's own interval.
    /// The check reads the stored trim without rebuilding it.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face or occurrence index is invalid.</exception>
    /// <exception cref="ArgumentException">The occurrence does not use a spatial edge.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepEdgeTrimCheck CheckEdgeTrim(BrepEdgeUseReference edgeUse, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var (face, trim, edge) = RequireFaceEdgeUse(edgeUse, new(edgeUse.Face, false), 0);
        if (trim.ParameterCurve is not { } curve)
            return new(BrepEdgeTrimIssues.MissingTrim);
        var ownerMatches = trim.UvOwnerNamespace == BrepUvTrimOwnerNamespace.Body;
        var issues = ownerMatches ? BrepEdgeTrimIssues.None : BrepEdgeTrimIssues.OwnerMismatch;
        if (edge.Curve is null)
            return new(issues | BrepEdgeTrimIssues.Unmeasured);
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!double.IsFinite(domain.Length))
            return new(issues | BrepEdgeTrimIssues.Unmeasured);

        var lower = edge.Curve.DomainStart;
        var upper = edge.Curve.DomainEnd;
        var lowerSlack = TrimEndpointSlack(lower);
        var upperSlack = TrimEndpointSlack(upper);
        if (Math.Abs(domain.Min - edge.Interval.Min) > (double.IsFinite(lower) ? lowerSlack : TrimEndpointSlack(edge.Interval.Min)) ||
            Math.Abs(domain.Max - edge.Interval.Max) > (double.IsFinite(upper) ? upperSlack : TrimEndpointSlack(edge.Interval.Max)))
            issues |= BrepEdgeTrimIssues.Retimed;
        if (domain.Min < lower - lowerSlack || domain.Max > upper + upperSlack)
            issues |= BrepEdgeTrimIssues.OutsideSpatialCurveDomain;

        var surface = face.NurbsForm;
        var bounds = surface.ActiveSurfaceBounds;
        var closedU = false;
        var closedV = false;
        int? poleTurn = null;
        try
        {
            closedU = face.Plane is null && surface.IsClosed(SurfaceParameterAxis.U, distanceTolerance: Tolerance);
            closedV = face.Plane is null && surface.IsClosed(SurfaceParameterAxis.V, distanceTolerance: Tolerance);
            var poles = face.Plane is null ? surface.FindSingularities(Tolerance / 2) : SurfaceBoundarySides.None;
            if ((closedU || closedV || poles != SurfaceBoundarySides.None) && domain.Length > 0)
            {
                var spline = BrepCurveGeometry.ToBoundedSpline(curve, domain, 0);
                var polygon = spline.ControlPoints;
                for (var i = 1; (closedU || closedV) && polygon.Length > 2 && i < polygon.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if ((closedU && Math.Abs(polygon[i].X - polygon[i - 1].X) >= .9 * bounds.Width) ||
                        (closedV && Math.Abs(polygon[i].Y - polygon[i - 1].Y) >= .9 * bounds.Height))
                    {
                        issues |= BrepEdgeTrimIssues.PeriodicJump;
                        break;
                    }
                }
                if (poles != SurfaceBoundarySides.None)
                {
                    poleTurn = FindPoleTrimTurn(spline, HasPolynomialTrimControls(curve), poles, bounds, cancellationToken);
                    if (poleTurn.HasValue)
                        issues |= BrepEdgeTrimIssues.PoleTurn;
                }
            }
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            issues |= BrepEdgeTrimIssues.Unmeasured;
        }

        double? length = null;
        if (ownerMatches)
        {
            try
            {
                length = MeasureEdgeValidationLength(domain, Lift, cancellationToken);
                if (length < edge.Tolerance)
                    issues |= BrepEdgeTrimIssues.ShorterThanTolerance;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
            {
                issues |= BrepEdgeTrimIssues.Unmeasured;
            }
        }
        BSplineKnotIssue? knotIssue = null;
        BSplineLowSpeedIssue? lowSpeed = null;
        BSplineSmallRadiusIssue? smallRadius = null;
        ParameterInterval? coincidentSpan = null;
        try
        {
            var spline = ReadKnotValidationSpline(curve);
            knotIssue = spline?.FindFirstKnotContinuityIssue(MapTangent, cancellationToken);
            if (knotIssue is { } knot)
                issues |= knot.Kind == BSplineKnotIssueKind.Unmeasured ? BrepEdgeTrimIssues.Unmeasured :
                    BrepEdgeTrimIssues.IrregularSplineKnot;
            if (spline is not null && knotIssue?.Kind != BSplineKnotIssueKind.FullMultiplicity)
            {
                // Tests 3 and 4 use the stored UV controls in their own coordinates.
                var (startCoincident, endCoincident) = CheckCoincidentSplineEnds(trim.Edge!.Value, edge, spline, cancellationToken);
                if (startCoincident)
                    issues |= BrepEdgeTrimIssues.StartCoincidentSplineControls;
                if (endCoincident)
                    issues |= BrepEdgeTrimIssues.EndCoincidentSplineControls;
            }
            lowSpeed = FindValidationLowSpeed(spline, cancellationToken);
            if (lowSpeed.HasValue)
                issues |= BrepEdgeTrimIssues.LowSplineSpeed;
            if (spline is not null)
            {
                var metric = ReadTrimMetricSpline(spline, face, bounds);
                coincidentSpan = metric.FindCoincidentControlSpan(SplineControlCoincidenceTolerance, cancellationToken);
                if (coincidentSpan.HasValue)
                    issues |= BrepEdgeTrimIssues.CoincidentSplineControls;
                var id = GetLoop(face.Loops[edgeUse.LoopIndex]).GetTrim(edgeUse.TrimIndex).Edge!.Value;
                var startStretch = 0d;
                var endStretch = 0d;
                smallRadius = metric.FindSmallCurvatureRadius(MeasureTangentStretch, cancellationToken);
                if (smallRadius is { } candidate && face.Plane is null &&
                    face.ProceduralBlend is null && face.ProceduralSweep is null &&
                    TrimImageRadius.ClearsWithEndStretches(
                        spline, surface, domain, candidate.Tolerance, startStretch, endStretch, cancellationToken))
                    smallRadius = null;
                if (smallRadius.HasValue)
                    issues |= BrepEdgeTrimIssues.SmallCurvatureRadius;

                double? MeasureTangentStretch(SplineKnotSide side, double limit)
                {
                    var stretch = ReadTangentRadiusStretch(id, edge, spline, metric, side, limit, cancellationToken);
                    if (side == SplineKnotSide.Right)
                        startStretch = stretch ?? 0;
                    else
                        endStretch = stretch ?? 0;
                    return stretch;
                }
            }
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            issues |= BrepEdgeTrimIssues.Unmeasured;
        }
        return new(issues, length)
        {
            PoleTurnControlIndex = poleTurn, KnotIssue = knotIssue, LowSpeedIssue = lowSpeed, SmallRadiusIssue = smallRadius,
            CoincidentControlSpan = coincidentSpan,
        };

        Vector3d? MapTangent(Point3d uv, Vector3d tangent, SplineKnotSide side)
        {
            if (face.ProceduralBlend is not null || face.ProceduralSweep is not null)
                return null;
            var u = face.Plane is null ? ResolveTrimCoordinate(uv.X, bounds.U, closedU) : uv.X;
            var v = face.Plane is null ? ResolveTrimCoordinate(uv.Y, bounds.V, closedV) : uv.Y;
            try
            {
                var (_, du, dv) = face.Plane is { } plane ? plane.EvaluateWithDerivatives(u, v) :
                    surface.EvaluateWithDerivatives(u, v, SurfaceSide(tangent.X), SurfaceSide(tangent.Y));
                return du.Scale(tangent.X).Add(dv.Scale(tangent.Y));
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
            {
                return null;
            }

            SplineKnotSide SurfaceSide(double rate) => (side == SplineKnotSide.Right ? rate >= 0 : rate < 0)
                ? SplineKnotSide.Right : SplineKnotSide.Left;
        }

        Point3d Lift(double parameter, SplineKnotSide side)
        {
            var uv = curve.Evaluate(parameter, side);
            var u = face.Plane is null ? ResolveTrimCoordinate(uv.X, bounds.U, closedU) : uv.X;
            var v = face.Plane is null ? ResolveTrimCoordinate(uv.Y, bounds.V, closedV) : uv.Y;
            return face.ProceduralBlend?.Evaluate(u, v, side) ?? face.ProceduralSweep?.Evaluate(u, v) ??
                face.Plane?.Evaluate(u, v) ?? surface.Evaluate(u, v);
        }
    }

    private static double TrimEndpointSlack(double parameter) => double.IsFinite(parameter)
        ? (100 * EdgeValidationZero) * (1 + Math.Abs(parameter)) : 0;

    private static double ResolveTrimCoordinate(double parameter, ParameterInterval domain, bool closed)
    {
        // Rational restriction can move a UV endpoint past its support boundary by a few ulps.
        var roundoff = 32 * (double.BitIncrement(1d) - 1) * Math.Max(domain.Length, domain.MaximumMagnitude);
        if (domain.Contains(parameter, roundoff))
            return domain.Clamp(parameter);
        if (!closed || !(domain.Length > 0))
            return parameter;
        var remainder = (parameter - domain.Min) % domain.Length;
        return remainder >= 0 ? domain.Min + remainder : domain.Max + remainder;
    }

    private static BSplineCurve? ReadKnotValidationSpline(ICurve3d curve) => curve switch
    {
        BSplineCurve spline => spline,
        BSplineCurve2d spline => spline.EmbeddedCurve.ToFiniteCartesianSpline(),
        HomogeneousBSplineCurve2d spline => spline.EmbeddedCurve.ToFiniteCartesianSpline(),
        HomogeneousBSplineCurve spline => spline.ToFiniteCartesianSpline(),
        Polyline3d polyline => polyline.ToBSplineCurve(),
        BoundedUvCurve bounded when ReadKnotValidationSpline(bounded.Source) is { } spline =>
            spline.Extract(new(bounded.DomainStart, bounded.DomainEnd)),
        _ => null,
    };

    private static BSplineCurve ReadTrimMetricSpline(BSplineCurve curve, BrepFace face, Bounds2d bounds)
    {
        if (face.Plane is { } plane)
            return ToMetricSpline(curve, plane.AxisU, plane.AxisV);
        var point = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
        if (TryMetric(new(point.X, point.Y), out var u, out var v) || TryMetric(bounds.Midpoint, out u, out v))
            return ToMetricSpline(curve, u, v);
        return curve;

        bool TryMetric(Point2d uv, out Vector3d du, out Vector3d dv)
        {
            du = dv = default;
            if (!bounds.Contains(uv))
                return false;
            try
            {
                (_, du, dv) = face.ProceduralBlend?.EvaluateWithDerivatives(uv.X, uv.Y, SplineKnotSide.Left) ??
                    face.ProceduralSweep?.EvaluateWithDerivatives(uv.X, uv.Y, 0, SplineKnotSide.Left, SplineKnotSide.Left) ??
                    face.NurbsForm.EvaluateWithDerivatives(uv.X, uv.Y, SplineKnotSide.Left, SplineKnotSide.Left);
                return du.TryNormalizeDirection(out var axis) && dv.Subtract(axis.Scale(dv.Dot(axis))).Length > 0;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
            {
                return false;
            }
        }
    }

    private static BSplineCurve ToMetricSpline(BSplineCurve curve, Vector3d axisU, Vector3d axisV)
    {
        var uLength = axisU.Length;
        var u = axisU.Divide(uLength);
        var parallel = axisV.Dot(u);
        var across = axisV.Cross(u).Length;
        var controls = curve.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var point = controls[i];
            controls[i] = new(Math.FusedMultiplyAdd(uLength, point.X, parallel * point.Y), across * point.Y, 0);
            if (!controls[i].IsFinite)
                throw new ArithmeticException("The trim's affine metric exceeds the finite range.");
        }
        return BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
    }
}
