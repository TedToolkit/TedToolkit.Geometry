using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents the outcome of solving planar sketch constraints.</summary>
public sealed class SketchSolveResult2d
{
    internal SketchSolveResult2d(ImmutableArray<SketchPoint2d> points, ImmutableArray<SketchSegment2d> segments,
        int? degreesOfFreedom, ImmutableArray<SketchCircle2d> circles = default, ImmutableArray<SketchArc2d> arcs = default,
        ImmutableArray<SketchConstraintRef2d> failingConstraints = default, bool exceededSolveBudget = false,
        ImmutableArray<bool> pointDetermined = default, ImmutableArray<bool> radiusDetermined = default,
        ImmutableArray<SketchConstraintRef2d> redundantConstraints = default,
        ImmutableArray<SketchConstraintRef2d> foldedConstraints = default,
        ImmutableDictionary<SketchConstraintRef2d, Vector2d>? distanceDirections = null, int dimensionContinuationSteps = 0,
        int linkContinuationSteps = 0, ImmutableArray<SketchCurveRef2d> failingOffsets = default,
        ImmutableArray<SketchConic2d> conics = default, ImmutableArray<SketchEllipse2d> ellipses = default,
        ImmutableArray<bool> ellipseRadiusDetermined = default, ImmutableArray<SketchControlSpline2d> controlSplines = default,
        ImmutableArray<SketchFitSpline2d> fitSplines = default, int offsetContinuationSteps = 0)
    {
        Points = points;
        Segments = segments;
        Circles = circles.IsDefault ? [] : circles;
        Arcs = arcs.IsDefault ? [] : arcs;
        Conics = conics.IsDefault ? [] : conics;
        Ellipses = ellipses.IsDefault ? [] : ellipses;
        ControlSplines = controlSplines.IsDefault ? [] : controlSplines;
        FitSplines = fitSplines.IsDefault ? [] : fitSplines;
        DegreesOfFreedom = degreesOfFreedom;
        FailingConstraints = failingConstraints.IsDefault ? [] : failingConstraints;
        ExceededSolveBudget = exceededSolveBudget;
        RedundantConstraints = redundantConstraints.IsDefault ? [] : redundantConstraints;
        FoldedConstraints = foldedConstraints.IsDefault ? [] : foldedConstraints;
        FailingOffsets = failingOffsets.IsDefault ? [] : failingOffsets;
        DistanceDirections = distanceDirections;
        DimensionContinuationSteps = dimensionContinuationSteps;
        LinkContinuationSteps = linkContinuationSteps;
        OffsetContinuationSteps = offsetContinuationSteps;
        PointDetermined = pointDetermined.IsDefault ? [] : pointDetermined;
        RadiusDetermined = radiusDetermined.IsDefault ? [] : radiusDetermined;
        EllipseRadiusDetermined = ellipseRadiusDetermined.IsDefault ? [] : ellipseRadiusDetermined;
        SegmentDetermined = degreesOfFreedom.HasValue
            ? Segments.Select(segment => PointDetermined[segment.Start] && PointDetermined[segment.End]).ToImmutableArray() : [];
        CircleDetermined = degreesOfFreedom.HasValue
            ? Circles.Select((circle, index) => PointDetermined[circle.Center] && RadiusDetermined[index]).ToImmutableArray() : [];
        ArcDetermined = degreesOfFreedom.HasValue
            ? Arcs.Select(arc => PointDetermined[arc.Center] && PointDetermined[arc.Start] &&
                PointDetermined[arc.End]).ToImmutableArray() : [];
        ConicDetermined = degreesOfFreedom.HasValue
            ? Conics.Select(conic => PointDetermined[conic.Start] && PointDetermined[conic.Apex] &&
                PointDetermined[conic.End]).ToImmutableArray() : [];
        EllipseDetermined = degreesOfFreedom.HasValue
            ? Ellipses.Select((ellipse, index) => PointDetermined[ellipse.Center] && PointDetermined[ellipse.MajorAxisEnd] &&
                EllipseRadiusDetermined[index]).ToImmutableArray() : [];
        ControlSplineDetermined = degreesOfFreedom.HasValue
            ? ControlSplines.Select(spline => spline.Points.All(point => PointDetermined[point])).ToImmutableArray() : [];
        FitSplineDetermined = degreesOfFreedom.HasValue
            ? FitSplines.Select(spline => spline.Points.All(point => PointDetermined[point]) &&
                (spline.TangentHandles.IsDefaultOrEmpty ||
                    spline.TangentHandles.All(point => PointDetermined[point]))).ToImmutableArray() : [];
    }

    /// <summary>Gets the points in their input order. An unsuccessful solve returns their original positions.</summary>
    public ImmutableArray<SketchPoint2d> Points { get; }

    /// <summary>Gets the segment endpoint bindings in their input order.</summary>
    public ImmutableArray<SketchSegment2d> Segments { get; }

    /// <summary>Gets whether each point has both coordinates determined. Empty on failure.</summary>
    public ImmutableArray<bool> PointDetermined { get; }

    /// <summary>Gets whether both endpoints of each segment are determined. Empty on failure.</summary>
    public ImmutableArray<bool> SegmentDetermined { get; }

    /// <summary>Gets whether each circle's radius is determined. Empty on failure.</summary>
    public ImmutableArray<bool> RadiusDetermined { get; }

    /// <summary>Gets whether each circle's center and radius are determined. Empty on failure.</summary>
    public ImmutableArray<bool> CircleDetermined { get; }

    /// <summary>Gets whether the center and both endpoints of each arc are determined. Empty on failure.</summary>
    public ImmutableArray<bool> ArcDetermined { get; }

    /// <summary>Gets whether all three control points of each conic are determined. Empty on failure.</summary>
    public ImmutableArray<bool> ConicDetermined { get; }

    /// <summary>Gets whether each ellipse's perpendicular semiaxis is determined. Empty on failure.</summary>
    public ImmutableArray<bool> EllipseRadiusDetermined { get; }

    /// <summary>Gets whether both defining points and the perpendicular semiaxis are determined. Empty on failure.</summary>
    public ImmutableArray<bool> EllipseDetermined { get; }

    /// <summary>Gets whether all control points of each spline are determined. Empty on failure.</summary>
    public ImmutableArray<bool> ControlSplineDetermined { get; }

    /// <summary>Gets whether each fit spline's sites and handles are determined. Empty on failure.</summary>
    public ImmutableArray<bool> FitSplineDetermined { get; }

    /// <summary>Gets the input addresses of constraints implicated in an unsuccessful solve, in family and index order.</summary>
    /// <remarks>
    /// Residual-based entries refer to the attempted pose. Exact equalities can identify a path between incompatible fixed values.
    /// An unsuccessful solve can have no entries if the cause has no driving constraint address.
    /// </remarks>
    public ImmutableArray<SketchConstraintRef2d> FailingConstraints { get; }

    /// <summary>Gets the satisfied driving constraints implied by earlier rows in their component. Empty on failure.</summary>
    /// <remarks>
    /// Intrinsic curve rows precede authored constraints. Authored order is taken from
    /// <see cref="SketchSolveRequest2d.ConstraintOrder"/>. Components exceeding 400 free variables are skipped.
    /// </remarks>
    public ImmutableArray<SketchConstraintRef2d> RedundantConstraints { get; }

    /// <summary>Gets the constraints whose stored orientation could not be kept after an edit.</summary>
    public ImmutableArray<SketchConstraintRef2d> FoldedConstraints { get; }

    /// <summary>Gets the output curve for an associative offset whose geometry could not be rebuilt.</summary>
    public ImmutableArray<SketchCurveRef2d> FailingOffsets { get; }

    /// <summary>Gets the number of intermediate dimension steps accepted during a successful edit.</summary>
    public int DimensionContinuationSteps { get; }

    /// <summary>Gets the number of intermediate poses accepted during a successful link refresh.</summary>
    public int LinkContinuationSteps { get; }

    /// <summary>Gets the number of intermediate poses accepted during successful offset attachment continuation.</summary>
    public int OffsetContinuationSteps { get; }

    internal ImmutableDictionary<SketchConstraintRef2d, Vector2d>? DistanceDirections { get; }

    /// <summary>Gets whether the size of the nonlinear system exceeded a solve budget.</summary>
    public bool ExceededSolveBudget { get; }

    /// <summary>Measures the segment on the positions carried by this result.</summary>
    /// <param name="segment">The zero-based index of the segment in <see cref="Segments"/>.</param>
    /// <returns>The endpoint distance in sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The segment index is outside the result.</exception>
    public double GetSegmentLength(int segment)
    {
        if ((uint)segment >= (uint)Segments.Length)
            throw new ArgumentOutOfRangeException(nameof(segment));

        var endpoints = Segments[segment];
        return Points[endpoints.Start].Position.DistanceTo(Points[endpoints.End].Position);
    }

    /// <summary>Measures the angle from positive X to the segment direction near the given reference angle.</summary>
    /// <param name="segment">The zero-based index in <see cref="Segments"/>.</param>
    /// <param name="near">The angle in radians about which to unwrap the measurement.</param>
    /// <returns>The measured angle within π radians of <paramref name="near"/>.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside the result or the reference angle is nonfinite.</exception>
    public double GetSegmentAngle(int segment, double near = 0)
    {
        if (!double.IsFinite(near))
            throw new ArgumentOutOfRangeException(nameof(near));

        var direction = GetSegmentDirection(segment);
        return near + SketchAngles2d.Wrap(Math.Atan2(direction.Y, direction.X) - near);
    }

    /// <summary>Measures the directed angle from the first segment to the second.</summary>
    /// <param name="first">The zero-based index of the first segment.</param>
    /// <param name="second">The zero-based index of the second segment.</param>
    /// <param name="flip">Whether to measure from the opposite direction of the first segment.</param>
    /// <returns>The angle in radians in one positive revolution.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A segment index is outside the result.</exception>
    public double GetSegmentAngleBetween(int first, int second, bool flip = false)
    {
        var angle = SketchAngles2d.Between(GetSegmentDirection(first), GetSegmentDirection(second));
        return SketchAngles2d.Positive(angle - (flip ? Math.PI : 0));
    }

    private Vector2d GetSegmentDirection(int segment)
    {
        if ((uint)segment >= (uint)Segments.Length)
            throw new ArgumentOutOfRangeException(nameof(segment));

        var endpoints = Segments[segment];
        return Points[endpoints.End].Position.OffsetFrom(Points[endpoints.Start].Position);
    }

    /// <summary>Gets the circle bindings and radii in request order. A failed solve retains the original radii.</summary>
    public ImmutableArray<SketchCircle2d> Circles { get; }

    /// <summary>Measures the diameter of a circle carried by this result.</summary>
    /// <param name="circle">The zero-based index in <see cref="Circles"/>.</param>
    /// <returns>The diameter in sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The circle index is outside the result.</exception>
    public double GetCircleDiameter(int circle)
    {
        if ((uint)circle >= (uint)Circles.Length)
            throw new ArgumentOutOfRangeException(nameof(circle));

        return 2 * Circles[circle].Radius;
    }

    /// <summary>Gets the arc bindings in request order. A failed solve retains their original orientation.</summary>
    public ImmutableArray<SketchArc2d> Arcs { get; }

    /// <summary>Gets the conic bindings in request order.</summary>
    public ImmutableArray<SketchConic2d> Conics { get; }

    /// <summary>Gets the ellipse bindings and perpendicular radii in request order.</summary>
    public ImmutableArray<SketchEllipse2d> Ellipses { get; }

    /// <summary>Gets the control splines in request order.</summary>
    public ImmutableArray<SketchControlSpline2d> ControlSplines { get; }

    /// <summary>Gets the fit spline bindings in request order.</summary>
    public ImmutableArray<SketchFitSpline2d> FitSplines { get; }

    /// <summary>Builds the cubic interpolant through the sites carried by this result.</summary>
    /// <param name="spline">The zero-based index in <see cref="FitSplines"/>.</param>
    /// <returns>The cubic in XY. Each piece uses its chord-length parameter width where representable.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The spline address is invalid.</exception>
    public BSplineCurve GetFitSpline(int spline) => BuildFitSpline(spline).Curve;

    private SketchFitSplineGeometry.FitCurve BuildFitSpline(int spline)
    {
        if ((uint)spline >= (uint)FitSplines.Length)
            throw new ArgumentOutOfRangeException(nameof(spline));
        return SketchFitSplineGeometry.Build(FitSplines[spline], Points.AsSpan());
    }

    /// <summary>Builds a planar B-spline over the positions carried by this result.</summary>
    /// <param name="spline">The zero-based index in <see cref="ControlSplines"/>.</param>
    /// <returns>The rational or polynomial spline in the XY plane.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The spline address is invalid.</exception>
    public BSplineCurve GetControlSpline(int spline)
    {
        if ((uint)spline >= (uint)ControlSplines.Length)
            throw new ArgumentOutOfRangeException(nameof(spline));

        var binding = ControlSplines[spline];
        Span<Point3d> controls = stackalloc Point3d[binding.Points.Length];
        for (var index = 0; index < controls.Length; index++)
        {
            var point = Points[binding.Points[index]].Position;
            controls[index] = new(point.X, point.Y, 0);
        }

        return SketchControlSplineGeometry.Build(binding, controls);
    }

    /// <summary>Measures the authored first and perpendicular semiaxis lengths.</summary>
    /// <param name="ellipse">The zero-based index in <see cref="Ellipses"/>.</param>
    /// <returns>The two semiaxis lengths in sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The ellipse address is invalid.</exception>
    public (double MajorRadius, double MinorRadius) GetEllipseRadii(int ellipse)
    {
        if ((uint)ellipse >= (uint)Ellipses.Length)
            throw new ArgumentOutOfRangeException(nameof(ellipse));

        var binding = Ellipses[ellipse];
        return (Points[binding.Center].Position.DistanceTo(Points[binding.MajorAxisEnd].Position), binding.MinorRadius);
    }

    /// <summary>Measures the current arc without adding a driving constraint.</summary>
    /// <param name="arc">The zero-based index in <see cref="Arcs"/>.</param>
    /// <returns>The radius, diameter, signed sweep in radians, and nonnegative length in sketch units.</returns>
    /// <remarks>The sweep of a collapsed arc depends on the directions of its remaining numerical offsets.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The arc index is outside the result.</exception>
    public (double Radius, double Diameter, double Sweep, double Length) GetArcDimensions(int arc)
    {
        if ((uint)arc >= (uint)Arcs.Length)
            throw new ArgumentOutOfRangeException(nameof(arc));

        var binding = Arcs[arc];
        var center = Points[binding.Center].Position;
        var start = Points[binding.Start].Position.OffsetFrom(center);
        var end = Points[binding.End].Position.OffsetFrom(center);
        var radius = start.Length;
        var sweep = SketchArc2d.CounterclockwiseSweep(start, end);
        return (radius, 2 * radius, binding.IsReversed ? -sweep : sweep, radius * SketchArc2d.LengthSweep(sweep));
    }

    /// <summary>Measures a point on a curve at a fraction of its stored span.</summary>
    /// <param name="curve">The addressed curve. A circle starts on the positive X axis.</param>
    /// <param name="fraction">The fraction from 0 through 1.</param>
    /// <returns>The point evaluated on the geometry carried by this result.</returns>
    /// <remarks>Free-form fractions use the cumulative lengths of 64 parameter-spaced chords per span.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The curve address or fraction is invalid.</exception>
    public Point2d GetPointAlong(SketchCurveRef2d curve, double fraction)
    {
        if (!(fraction >= 0 && fraction <= 1))
            throw new ArgumentOutOfRangeException(nameof(fraction));

        if (curve.Kind == SketchCurveKind2d.Segment && (uint)curve.Index < (uint)Segments.Length)
        {
            var segment = Segments[curve.Index];
            return SketchCurveMeasurements2d.AtSegmentFraction(Points[segment.Start].Position,
                Points[segment.End].Position, fraction);
        }

        if (curve.Kind == SketchCurveKind2d.Arc && (uint)curve.Index < (uint)Arcs.Length)
        {
            var arc = Arcs[curve.Index];
            return SketchCurveMeasurements2d.AtArcFraction(Points[arc.Center].Position,
                Points[arc.Start].Position, Points[arc.End].Position, fraction);
        }

        if (curve.Kind == SketchCurveKind2d.Circle && (uint)curve.Index < (uint)Circles.Length)
        {
            var circle = Circles[curve.Index];
            return SketchCurveMeasurements2d.Add(Points[circle.Center].Position,
                SketchCurveMeasurements2d.CircleFractionDirection(circle.Radius, fraction) * circle.Radius);
        }

        if (curve.Kind == SketchCurveKind2d.Conic && (uint)curve.Index < (uint)Conics.Length)
        {
            var conic = Conics[curve.Index];
            var start = Points[conic.Start].Position;
            var weight = SketchConicGeometry.Weight(conic.Rho);
            var span = SketchConicGeometry.Create(Points[conic.Apex].Position.OffsetFrom(start),
                Points[conic.End].Position.OffsetFrom(start), weight);
            var at = span.Evaluate(SketchConicGeometry.AlongParameter(span, weight, fraction));
            return SketchCurveMeasurements2d.Add(start, new(at.X, at.Y));
        }

        if (curve.Kind == SketchCurveKind2d.Ellipse && (uint)curve.Index < (uint)Ellipses.Length)
        {
            var ellipse = Ellipses[curve.Index];
            var center = Points[ellipse.Center].Position;
            var axis = Points[ellipse.MajorAxisEnd].Position.OffsetFrom(center);
            var major = axis.Length;
            if (major <= 1e-12)
                return center;

            var direction = axis * (1 / major);
            var (point, _, _) = SketchEllipseGeometry.Along(major, ellipse.MinorRadius, fraction, derivatives: false);
            return SketchCurveMeasurements2d.Add(center,
                direction * point.X + SketchEllipseGeometry.Perpendicular(direction) * point.Y);
        }

        if (curve.Kind == SketchCurveKind2d.ControlSpline)
        {
            var spline = GetControlSpline(curve.Index);
            var spans = fraction is 0 or 1 ? [] : SketchControlSplineGeometry.GetSamplingSpans(spline);
            var (parameter, side) = SketchControlSplineGeometry.GetAlongParameter(spline, spans, fraction);
            var point = spline.Evaluate(parameter, side);
            return new(point.X, point.Y);
        }

        if (curve.Kind == SketchCurveKind2d.FitSpline)
        {
            var point = BuildFitSpline(curve.Index).AtFraction(fraction);
            return new(point.X, point.Y);
        }

        throw new ArgumentOutOfRangeException(nameof(curve));
    }

    /// <summary>Measures a directed gap to a circle or to an arc's supporting circle.</summary>
    /// <param name="point">The point index in <see cref="Points"/>.</param>
    /// <param name="curve">The addressed circle or arc.</param>
    /// <param name="inside">Whether the gap is positive on the inside.</param>
    /// <returns>The signed gap in sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The point or curve address is invalid.</exception>
    public double GetPointRoundDistance(int point, SketchCurveRef2d curve, bool inside = false)
    {
        if ((uint)point >= (uint)Points.Length)
            throw new ArgumentOutOfRangeException(nameof(point));

        var (center, radius) = GetSupportingCircle(curve);
        var gap = Points[point].Position.DistanceTo(center) - radius;
        return inside ? -gap : gap;
    }

    /// <summary>Measures the directed gap from a segment's supporting line to a supporting circle.</summary>
    /// <param name="segment">The segment index.</param>
    /// <param name="round">The circle or arc address.</param>
    /// <param name="inside">Whether the gap is positive when the line crosses the circle.</param>
    /// <returns>The signed gap in sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A curve address is invalid.</exception>
    public double GetLineRoundDistance(int segment, SketchCurveRef2d round, bool inside = false)
    {
        var (center, radius) = GetSupportingCircle(round);
        var direction = GetSegmentDirection(segment);
        var offset = center.OffsetFrom(Points[Segments[segment].Start].Position);
        var gap = Math.Abs(SketchCurveMeasurements2d.SignedLineDistance(direction, offset)) - radius;
        return inside ? -gap : gap;
    }

    /// <summary>Measures the selected gap between the supporting circles of two curves.</summary>
    /// <param name="first">The first circle or arc address.</param>
    /// <param name="second">The second circle or arc address.</param>
    /// <param name="kind">The edge relationship to measure.</param>
    /// <returns>The signed gap in sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A curve address or gap mode is invalid.</exception>
    public double GetRoundDistance(SketchCurveRef2d first, SketchCurveRef2d second, RoundGapKind kind = RoundGapKind.Apart)
    {
        var (centerA, radiusA) = GetSupportingCircle(first);
        var (centerB, radiusB) = GetSupportingCircle(second);
        return SketchCurveMeasurements2d.RoundGap(centerA.DistanceTo(centerB), radiusA, radiusB, kind);
    }

    /// <summary>Measures the center separation plus the radii of the two arc caps.</summary>
    /// <param name="firstArc">The first arc index.</param>
    /// <param name="secondArc">The second arc index.</param>
    /// <returns>The overall slot length in sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An arc index is outside the result.</exception>
    public double GetSlotOverallLength(int firstArc, int secondArc)
    {
        var (centerA, radiusA) = GetSupportingCircle(new(SketchCurveKind2d.Arc, firstArc));
        var (centerB, radiusB) = GetSupportingCircle(new(SketchCurveKind2d.Arc, secondArc));
        return centerA.DistanceTo(centerB) + radiusA + radiusB;
    }

    private (Point2d Center, double Radius) GetSupportingCircle(SketchCurveRef2d curve)
    {
        if (curve.Kind == SketchCurveKind2d.Circle && (uint)curve.Index < (uint)Circles.Length)
        {
            var circle = Circles[curve.Index];
            return (Points[circle.Center].Position, circle.Radius);
        }

        if (curve.Kind == SketchCurveKind2d.Arc && (uint)curve.Index < (uint)Arcs.Length)
        {
            var arc = Arcs[curve.Index];
            var center = Points[arc.Center].Position;
            return (center, Points[arc.Start].Position.DistanceTo(center));
        }

        throw new ArgumentOutOfRangeException(nameof(curve));
    }

    /// <summary>Measures the unsigned distance from a point to a segment's supporting line.</summary>
    /// <param name="point">The zero-based index in <see cref="Points"/>.</param>
    /// <param name="segment">The zero-based index in <see cref="Segments"/>.</param>
    /// <returns>The unsigned distance in sketch units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A point or segment index is outside the result.</exception>
    public double GetPointLineDistance(int point, int segment)
    {
        if ((uint)point >= (uint)Points.Length)
            throw new ArgumentOutOfRangeException(nameof(point));

        var direction = GetSegmentDirection(segment);
        var fromStart = Points[point].Position.OffsetFrom(Points[Segments[segment].Start].Position);
        return Math.Abs(SketchCurveMeasurements2d.SignedLineDistance(direction, fromStart));
    }

    /// <summary>Gets the local degrees of freedom in the solution, or <see langword="null"/> when the solve fails.</summary>
    public int? DegreesOfFreedom { get; }

    /// <summary>Gets whether the solver found a solution.</summary>
    public bool Succeeded => DegreesOfFreedom.HasValue;
}
