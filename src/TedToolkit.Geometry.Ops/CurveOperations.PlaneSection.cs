// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts plane_section and plane_crossings in solidcore-ops/src/curve.rs and solidcore/src/intersect/api_intersectors.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    private const double PlaneSectionTolerance = 1e-5;
    private const double PlaneSectionParameterTolerance = 1e-12;
    private const double PlaneSectionFrameTolerance = 1e-8;
    private const double PlaneSectionParallelAngle = .0001 * Math.PI / 180;
    private static readonly CurvePlaneSectionRecord WholePlaneSection = new(true, [], []);

    /// <summary>Finds isolated contacts and coplanar parts of a free curve against an infinite plane.</summary>
    /// <param name="curve">A line, polyline, circle, ellipse, or continuous spatial spline record with positive weights if rational.</param>
    /// <param name="start">The finite first parameter in the curve record's chart.</param>
    /// <param name="end">The finite last parameter, no smaller than <paramref name="start"/>.</param>
    /// <param name="plane">The plane origin and orthonormal axes, with components of magnitude at most 1e9.</param>
    /// <returns>The whole-interval classification, isolated points in the plane chart, and any coplanar parts in the original curve chart.</returns>
    /// <remarks>
    /// Uses the model zone tolerance of 1e-5. Isolated contacts at either bound count. A contact at the
    /// parameter of a coplanar part's end belongs to that part. Repeated isolated positions use the earliest hit.
    /// The line chart assigns zero and one to the record endpoints and supports continuation. Polylines use vertex indices.
    /// Line contacts use the kernel plane chart. Near-parallel sections clip to that chart before dropping their endpoints back to the line.
    /// Splines use their active knot intervals. Circle and ellipse queries use a positive interval of at most one turn in radians.
    /// Conic bounds within 1e-9 degrees of a quarter turn snap to that quarter turn.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="curve"/> is null.</exception>
    /// <exception cref="ArgumentException">The plane axes or curve geometry are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval is invalid for the curve.</exception>
    /// <exception cref="NotSupportedException">The curve or its requested parameter range has no supported form.</exception>
    /// <exception cref="ArithmeticException">The section exceeds the available numerical range.</exception>
    public static CurvePlaneSectionRecord FindPlaneSection(CurveRecord curve, double start, double end, FrameRecord plane)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!double.IsFinite(start))
            throw new ArgumentOutOfRangeException(nameof(start));
        if (!(start <= end && double.IsFinite(end - start)))
            throw new ArgumentOutOfRangeException(nameof(end), "The interval must have finite, ordered endpoints and width.");

        var chart = ReadPlaneSectionChart(plane);
        if (curve is not (SegmentRecord or PolylineRecord or CircleRecord or EllipseRecord or SplineCurveRecord or HomogeneousSplineCurveRecord))
            throw new NotSupportedException("The section requires a supported free spatial curve record.");
        CheckRayQueryCurve(curve);
        var range = new ParameterInterval(start, end);
        if (curve is SegmentRecord line)
            return SectionPlaneLine(new(Read(line.Start), Read(line.End)), range, chart);

        var source = CurveConverter.ToKernel(curve);
        return source switch
        {
            Circle3d circle => SectionPlaneConic(circle.Frame, circle.Radius, circle.Radius, range, chart),
            Ellipse3d ellipse => SectionPlaneConic(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, range, chart),
            _ => SectionPlaneSpline(source, range, chart),
        };
    }

    /// <summary>Finds the isolated contacts of a free curve with an infinite plane.</summary>
    /// <param name="curve">The free spatial curve record.</param>
    /// <param name="start">The inclusive first parameter in the curve record's chart.</param>
    /// <param name="end">The inclusive last parameter in the curve record's chart.</param>
    /// <param name="plane">The plane origin and orthonormal axes of the returned coordinates.</param>
    /// <returns>The isolated contacts in curve order. A whole coplanar interval produces an empty collection.</returns>
    /// <inheritdoc cref="FindPlaneSection" path="/exception"/>
    public static ImmutableArray<Coordinate2> FindPlaneCrossings(CurveRecord curve, double start, double end, FrameRecord plane) =>
        FindPlaneSection(curve, start, end, plane).Points;

    private static PlaneSectionChart ReadPlaneSectionChart(FrameRecord plane)
    {
        if (!FitsRayCoordinate(plane.Origin, 1e9) || !FitsRayCoordinate(plane.XAxis, 1e9) || !FitsRayCoordinate(plane.YAxis, 1e9))
            throw new ArgumentException("The plane has a component outside the finite coordinate limits.", nameof(plane));
        var x = ReadVector(plane.XAxis);
        var y = ReadVector(plane.YAxis);
        if (Math.Abs(x.Length - 1) > PlaneSectionFrameTolerance || Math.Abs(y.Length - 1) > PlaneSectionFrameTolerance ||
            Math.Abs(x.Dot(y)) > PlaneSectionFrameTolerance || !Frame3d.TryCreate(Read(plane.Origin), x, y, out var canonical))
            throw new ArgumentException("The plane axes must be unit and perpendicular.", nameof(plane));
        // Frame3d canonicalizes at the native placement thresholds. Results use the supplied axes.
        return new(new(canonical.Origin, canonical.ZAxis), canonical, x, y);
    }

    private static CurvePlaneSectionRecord SectionPlaneLine(LineSegment3d line, ParameterInterval range, PlaneSectionChart chart)
    {
        var direction = line.End.OffsetFrom(line.Start);
        var first = line.Evaluate(range.Min);
        var last = line.Evaluate(range.Max);
        if (!first.IsFinite || !last.IsFinite)
            throw new ArithmeticException("The bounded line endpoints exceed the finite coordinate range.");
        var speed = direction.Length;
        if (speed * range.Length < PlaneSectionParameterTolerance)
            return SectionPlaneLinePoint(first, chart.Canonical.DropToPlane(first), chart);
        if (speed < PlaneSectionParameterTolerance)
            throw new ArithmeticException("The line direction is numerically singular.");

        var denominator = chart.Plane.Normal.Dot(direction);
        if (Math.Atan2(Math.Abs(denominator), chart.Plane.Normal.Cross(direction).Length) < PlaneSectionParallelAngle)
            return SectionNearParallelPlaneLine(new(line.Start, direction), first, last, range, chart);

        var x = chart.Canonical.XAxis;
        var y = chart.Canonical.YAxis;
        var againstLine = direction.Scale(-1);
        var cross = x.Cross(y);
        var determinant = cross.Dot(againstLine);
        if (Math.Abs(determinant) < PlaneSectionParameterTolerance)
            throw new ArithmeticException("The line-plane crossing is numerically singular.");

        var relative = line.Start.OffsetFrom(chart.Plane.Origin);
        var parameter = cross.Dot(relative) / determinant;
        if (!range.Contains(parameter))
            return new(false, [], []);
        var uv = new Point2d(relative.Cross(y).Dot(againstLine) / determinant, x.Cross(relative).Dot(againstLine) / determinant);
        return SectionPlaneLinePoint(line.Evaluate(parameter), uv, chart);
    }

    private static CurvePlaneSectionRecord SectionPlaneLinePoint(Point3d point, Point2d uv, PlaneSectionChart chart)
    {
        var foot = chart.Canonical.EvaluatePlane(Bounds2d.Unbounded.Clamp(uv));
        if (!point.IsFinite || !uv.IsFinite || !foot.IsFinite)
            throw new ArithmeticException("A line contact exceeds the finite range of the plane chart.");
        return foot.OffsetFrom(point).Length <= PlaneSectionTolerance ? MakePlaneSection(chart, [point], []) : new(false, [], []);
    }

    private static CurvePlaneSectionRecord SectionNearParallelPlaneLine(Line3d line, Point3d first, Point3d last,
        ParameterInterval range, PlaneSectionChart chart)
    {
        var uvStart = chart.Canonical.DropToPlane(first);
        var uvDelta = chart.Canonical.DropToPlane(last).OffsetFrom(uvStart);
        if (!uvStart.IsFinite || !double.IsFinite(uvDelta.X) || !double.IsFinite(uvDelta.Y))
            throw new ArithmeticException("The projected line interval exceeds the finite coordinate range.");
        if (!Bounds2d.Unbounded.TryIntersectLine(uvStart, uvDelta, out var clipped))
            return new(false, [], []);
        var firstFraction = Math.Max(0, clipped.Min);
        var lastFraction = Math.Min(1, clipped.Max);
        if (firstFraction > lastFraction + PlaneSectionParameterTolerance)
            return new(false, [], []);

        var firstDrop = chart.Canonical.EvaluatePlane(uvStart.Along(uvDelta, firstFraction));
        var lastDrop = chart.Canonical.EvaluatePlane(uvStart.Along(uvDelta, lastFraction));
        var firstParameter = line.ClosestParameterTo(firstDrop);
        var lastParameter = line.ClosestParameterTo(lastDrop);
        var firstOnLine = line.Evaluate(firstParameter);
        var lastOnLine = line.Evaluate(lastParameter);
        if (!firstDrop.IsFinite || !lastDrop.IsFinite || !firstOnLine.IsFinite || !lastOnLine.IsFinite ||
            !double.IsFinite(firstParameter) || !double.IsFinite(lastParameter))
            throw new ArithmeticException("The near-parallel line projection exceeds the finite coordinate range.");
        if (firstOnLine.OffsetFrom(firstDrop).Length > PlaneSectionTolerance ||
            lastOnLine.OffsetFrom(lastDrop).Length > PlaneSectionTolerance)
            return new(false, [], []);
        if (ParameterInterval.Same(firstParameter, lastParameter))
            throw new NotSupportedException("The collapsed near-parallel projection requires a general coincidence solve.");

        var section = new ParameterInterval(range.Clamp(firstParameter), range.Clamp(lastParameter));
        if (CoversPlaneSection([section], range))
            return WholePlaneSection;
        return new(false, [], [new(new(section.Min, section.Max), Write(line.Evaluate(section.Min)), Write(line.Evaluate(section.Max)))]);
    }

    private static CurvePlaneSectionRecord SectionPlaneSpline(ICurve3d source, ParameterInterval range, PlaneSectionChart chart)
    {
        if (range.Min < source.DomainStart || range.Max > source.DomainEnd)
            throw new ArgumentOutOfRangeException(nameof(range), "The interval is outside the spline's active domain.");
        var form = ExactCurveSplineForm.Read(source, range) ??
                   throw new NotSupportedException("The section requires a spline with a finite Cartesian control net.");
        var spline = form.Spline;
        if (ReadCrossingBreaks(spline).Any(knot => range.Min < knot && knot < range.Max))
            throw new NotSupportedException("The interval crosses a spline break of full knot multiplicity.");
        if (range.Length == 0 || spline.ControlPoints.IndexOfAnyExcept(spline.ControlPoints[0]) < 0)
            return MakePlaneSection(chart, [source.Evaluate(range.Min)], []);

        var intersections = spline.IntersectPlane(chart.Plane, range, PlaneSectionTolerance);
        var spans = intersections.Where(hit => hit.IsRange).Select(hit => hit.Parameters).ToArray();
        if (CoversPlaneSection(spans, range))
            return WholePlaneSection;

        var parts = spans.Select(span => new CurvePlanePartRecord(new(span.Min, span.Max),
            Write(source.Evaluate(span.Min, SplineKnotSide.Right)), Write(source.Evaluate(span.Max, SplineKnotSide.Left)))).ToImmutableArray();
        // IntersectPlane already classifies shared exact endpoints as part of their ranges.
        var near = spline.FindPlaneNearContacts(chart.Plane, range, PlaneSectionTolerance, roundoff: 0)
            .Where(hit => !parts.Any(part => IsSharedPlaneSectionEndpoint(hit, part.Interval.Start, part.Start) ||
                                            IsSharedPlaneSectionEndpoint(hit, part.Interval.End, part.End)));
        var points = intersections.Where(hit => !hit.IsRange)
            .Concat(near)
            .OrderBy(hit => hit.Parameters.Min)
            .Select(hit => source.Evaluate(hit.Parameters.Min, hit.Side));
        return MakePlaneSection(chart, points, parts);
    }

    private static bool CoversPlaneSection(ParameterInterval[] spans, ParameterInterval range)
    {
        var reach = range.Min;
        foreach (var span in spans)
        {
            if (span.Min - reach > PlaneSectionParameterTolerance)
                return false;
            reach = Math.Max(reach, span.Max);
        }
        return spans.Length != 0 && range.Max - reach <= PlaneSectionParameterTolerance;
    }

    private static bool IsSharedPlaneSectionEndpoint(CurvePlaneIntersection hit, double parameter, Coordinate3 point) =>
        Math.Abs(hit.Parameters.Min - parameter) <= PlaneSectionParameterTolerance &&
        hit.Point.OffsetFrom(Read(point)).Length <= PlaneSectionTolerance;

    private static CurvePlaneSectionRecord SectionPlaneConic(Frame3d frame, double xRadius, double yRadius,
        ParameterInterval range, PlaneSectionChart chart)
    {
        if (!(range.Length > 0 && range.Length <= Math.Tau + PlaneSectionParameterTolerance))
            throw new ArgumentOutOfRangeException(nameof(range), "A conic section requires a positive interval of at most one turn.");

        var (reduced, authoredTurnOffset) = ReadClosestPointConicRange(range);
        if (reduced.Min < -Math.Tau - PlaneSectionParameterTolerance || reduced.Max > Math.Tau + PlaneSectionParameterTolerance ||
            Math.Abs(authoredTurnOffset) * 2.220446049250313e-16 > PlaneSectionParameterTolerance)
            throw new NotSupportedException("The conic interval cannot be reduced to a first turn at the supported precision.");
        if (Math.Max(xRadius, yRadius) * reduced.Length < PlaneSectionParameterTolerance)
            return MakePlaneSection(chart, [PointAt(reduced.Min)], []);

        var a = chart.Plane.Normal.Dot(frame.XAxis) * xRadius;
        var b = chart.Plane.Normal.Dot(frame.YAxis) * yRadius;
        var height = chart.Height(frame.Origin);
        var amplitude = double.Hypot(a, b);
        if (Math.Abs(height) + amplitude <= PlaneSectionTolerance)
            return WholePlaneSection;
        var heightRoundoff = 8 * 2.220446049250313e-16 * (Math.Abs(a) + Math.Abs(b) + Math.Abs(height));
        if (amplitude == 0 || Math.Abs(height) - amplitude > heightRoundoff)
            return new(false, [], []);

        // The plane height along the conic is h + a*cos(t) + b*sin(t).
        var phase = Math.Atan2(b, a);
        var delta = Math.Acos(Math.Clamp(-height / amplitude, -1, 1));
        var roots = new List<(double Parameter, Point3d Point)>(2);
        AddRoot(phase - delta);
        AddRoot(phase + delta);
        roots.Sort(static (first, last) => first.Parameter.CompareTo(last.Parameter));
        return MakePlaneSection(chart, roots.Select(root => root.Point), []);

        Point3d PointAt(double angle) => PlanarConic.EvaluateAngularJet(frame, xRadius, yRadius, angle).Position;

        void AddRoot(double angle)
        {
            var turns = Math.Floor((reduced.Min - angle) / Math.Tau);
            var first = Math.FusedMultiplyAdd(turns, Math.Tau, angle);
            var next = Math.FusedMultiplyAdd(turns + 1, Math.Tau, angle);
            // A clamped seam candidate can precede another winding strictly inside the interval.
            if (TryAdd(first, 0) || TryAdd(next, 0) || TryAdd(first, PlaneSectionParameterTolerance))
                return;
            TryAdd(next, PlaneSectionParameterTolerance);

            bool TryAdd(double parameter, double slack)
            {
                if (!reduced.Contains(parameter, slack))
                    return false;
                var station = reduced.Clamp(parameter);
                var point = PointAt(station);
                if (Math.Abs(chart.Height(point)) > PlaneSectionTolerance)
                    return false;
                roots.Add((station, point));
                return true;
            }
        }
    }

    private static CurvePlaneSectionRecord MakePlaneSection(PlaneSectionChart chart, IEnumerable<Point3d> points,
        ImmutableArray<CurvePlanePartRecord> parts)
    {
        var firstHits = new List<Point3d>();
        var coordinates = ImmutableArray.CreateBuilder<Coordinate2>();
        foreach (var point in points)
        {
            if (Math.Abs(chart.Height(point)) > PlaneSectionTolerance)
                continue;
            if (firstHits.Any(previous => previous.OffsetFrom(point).Length <= PlaneSectionTolerance))
                continue;
            var uv = chart.CoordinatesOf(point);
            firstHits.Add(point);
            coordinates.Add(new(uv.X, uv.Y));
        }
        return new(false, coordinates.ToImmutable(), parts);
    }

    private readonly record struct PlaneSectionChart(Plane3d Plane, Frame3d Canonical, Vector3d X, Vector3d Y)
    {
        internal Point2d CoordinatesOf(Point3d point)
        {
            var offset = point.OffsetFrom(Plane.Origin);
            var uv = new Point2d(offset.Dot(X), offset.Dot(Y));
            return uv.IsFinite ? uv : throw new ArithmeticException("A section point exceeds the finite range of the plane chart.");
        }

        internal double Height(Point3d point)
        {
            var height = point.GetSignedProjection(Plane.Origin, Plane.Normal);
            return double.IsFinite(height) ? height : throw new ArithmeticException("A plane height exceeds the finite coordinate range.");
        }
    }
}
