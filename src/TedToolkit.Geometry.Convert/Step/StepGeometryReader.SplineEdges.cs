// Adapts open_or_closed in SolidCore's solidcore-step/src/topology.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static StepEdgeCurve BoundPolylineEdge(ulong id, Polyline3d polyline, StepVertex start, StepVertex end,
        bool sameSense, double tolerance) =>
        BoundSplineEdge(id, PolylineSupportSpline(id, polyline), start, end, sameSense, tolerance, polyline);

    private static BSplineCurve PolylineSupportSpline(ulong id, Polyline3d polyline)
    {
        var points = polyline.Points;
        for (var i = 1; i < points.Length; i++)
            if (points[i - 1] == points[i])
                throw new StepGeometryException(id, "The polyline support has consecutive repeated points.");
        return polyline.ToBSplineCurve();
    }

    internal static StepEdgeCurve BoundSplineEdge(ulong id, BSplineCurve spline, StepVertex start, StepVertex end,
        bool sameSense, double tolerance, Polyline3d? polyline = null, bool projectToNearest = false)
    {
        if (polyline is null && !projectToNearest && spline.IsClamped)
            spline = ResolveSplineEdgeKnotClock(id, spline);
        ICurve3d source = (ICurve3d?)polyline ?? spline;
        var first = spline.Evaluate(spline.DomainStart);
        var last = spline.Evaluate(spline.DomainEnd, SplineKnotSide.Left);
        var period = spline.DomainEnd - spline.DomainStart;
        var knotSlack = 1e-9 * period;
        var closes = first.OffsetFrom(last).Length <=
            Math.Max(tolerance, 1e-9 * (1 + first.OffsetFrom(default).Length));
        if (start.Point == end.Point)
        {
            if (!closes)
                return BoundLoopOnOpenSpline(id, spline, source, start, end, tolerance);
            if (AtSeam(start.Point))
                return new(id, source, new(spline.DomainStart, spline.DomainEnd), start, end, false, false);

            var at = Project(start.Point);
            var shifted = MoveSplineSeam(id, spline, at);
            return new(id, shifted, new(shifted.DomainStart, shifted.DomainEnd), start, end, false, false);
        }

        var t0 = Project(start.Point);
        var t1 = Project(end.Point);
        if (!closes)
        {
            if (Math.Abs(t0 - t1) <= knotSlack)
                throw new StepGeometryException(id, "The open spline edge has an empty interval.");
            var reversed = t0 > t1;
            return new(id, source, new(t0, t1), reversed ? end : start, reversed ? start : end, reversed, sameSense == reversed);
        }

        var fromVertex = sameSense ? start : end;
        var toVertex = sameSense ? end : start;
        var from = sameSense ? t0 : t1;
        var to = sameSense ? t1 : t0;
        if (!(from + knotSlack < to))
        {
            var fromAtEnd = spline.DomainEnd - from <= knotSlack;
            var toAtStart = to - spline.DomainStart <= knotSlack;
            var fromNear = fromAtEnd || AtSeam(fromVertex.Point);
            var toNear = toAtStart || AtSeam(toVertex.Point);
            if (fromNear && toNear && !(fromAtEnd && toAtStart))
                throw new StepGeometryException(id, "A short edge across the closed spline's seam has no reliable interval.");
            if (fromNear)
                from = spline.DomainStart;
            if (toNear)
                to = spline.DomainEnd;
        }
        if (Math.Abs(from - to) <= knotSlack)
            throw new StepGeometryException(id, "The closed spline edge has an empty interval.");
        if (from < to)
            return new(id, source, new(from, to), fromVertex, toVertex, !sameSense, false);
        var restarted = MoveSplineSeam(id, spline, from);
        var restartedEnd = to == spline.DomainStart ? spline.DomainEnd : to + period;
        return new(id, restarted, new(from, restartedEnd), fromVertex, toVertex, !sameSense, false);

        bool AtSeam(Point3d p) => Math.Min(p.OffsetFrom(first).Length, p.OffsetFrom(last).Length) <= tolerance;

        double Project(Point3d point)
        {
            double? projected;
            if (polyline is not null || projectToNearest)
                projected = spline.SolvePoint(point, new(SingleResult: true)) is [var closest] ? closest.Parameters.Min : null;
            else
                projected = ProjectTrimPoint(spline, point, tolerance);
            if (projected is not double t)
                throw new StepGeometryException(id, "An edge vertex is off its spline support.");
            var best = knotSlack;
            var result = t;
            foreach (var knot in spline.Knots)
            {
                var gap = Math.Abs(knot - t);
                if (gap < best && spline.DomainStart <= knot && knot <= spline.DomainEnd &&
                    spline.Evaluate(knot).OffsetFrom(point).Length <= tolerance)
                {
                    best = gap;
                    result = knot;
                }
            }
            return result;
        }
    }

    private static StepEdgeCurve BoundLoopOnOpenSpline(ulong id, BSplineCurve spline, ICurve3d source, StepVertex start, StepVertex end,
        double tolerance)
    {
        var hits = spline.SolvePoint(start.Point, new(CurvePointQuery.Intersect, tolerance));
        if (hits.Length != 2 || hits[0].Parameters.Length != 0 || hits[1].Parameters.Length != 0)
            throw new StepGeometryException(id, "A closed edge on an open spline requires exactly two passes through its vertex.");
        return new(id, source, new(hits[0].Parameters.Min, hits[1].Parameters.Min), start, end, false, false);
    }

    private static BSplineCurve MoveSplineSeam(ulong id, BSplineCurve spline, double start)
    {
        try
        {
            return spline.MoveSeam(start);
        }
        catch (InvalidOperationException exception)
        {
            throw new StepGeometryException(id, "The spline endpoints cannot be joined at the original seam.", exception);
        }
    }
}
