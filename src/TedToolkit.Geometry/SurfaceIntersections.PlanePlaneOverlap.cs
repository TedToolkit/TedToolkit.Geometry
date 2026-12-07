namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private readonly record struct PlaneWindowVertex(Point2d First, Point2d Second);

    private static PlanePlaneIntersection IntersectCoplanarRectangles(PlaneRectangle first, PlaneRectangle second,
        Vector3d delta, double tolerance)
    {
        var middleInSecond = second.Project(delta.Scale(-1));
        var uInSecond = second.Project(first.Plane.AxisU);
        var vInSecond = second.Project(first.Plane.AxisV);
        var (min, max) = (first.Relative.Min, first.Relative.Max);
        // Clockwise on the second plane is harmless. The traversal follows the first chart.
        List<PlaneWindowVertex> polygon = [Vertex(min), Vertex(new(max.X, min.Y)), Vertex(max), Vertex(new(min.X, max.Y))];
        polygon = ClipPlanePolygon(polygon, second.Relative.U, true, true);
        polygon = ClipPlanePolygon(polygon, second.Relative.U, true, false);
        polygon = ClipPlanePolygon(polygon, second.Relative.V, false, true);
        polygon = ClipPlanePolygon(polygon, second.Relative.V, false, false);
        if (polygon.Count == 0)
            return new(PlanePlaneIntersectionKind.None, true, [], 0);

        var far = 0d;
        var (lo, hi) = (0, 0);
        for (var i = 0; i < polygon.Count; i++)
            for (var j = i + 1; j < polygon.Count; j++)
            {
                var distance = Along(polygon[i], polygon[j]).Length;
                if (!double.IsFinite(distance))
                    throw new ArithmeticException("The common plane region exceeds the finite range.");
                if (distance > far)
                    (far, lo, hi) = (distance, i, j);
            }
        if (far == 0)
            return FinishPlaneIntersection(first, second, true, PlanePlaneIntersectionKind.Point, [Sample(polygon[0])], tolerance);

        var direction = Along(polygon[lo], polygon[hi]).Divide(far);
        var roundoff = Math.Min(PlaneClipRoundoff * far, tolerance / 16);
        if (polygon.All(vertex => Along(polygon[lo], vertex).Cross(direction).Length <= roundoff))
        {
            var start = Sample(polygon[lo]);
            var end = Sample(polygon[hi]);
            return start.Point == end.Point
                ? FinishPlaneIntersection(first, second, true, PlanePlaneIntersectionKind.Point, [start], tolerance)
                : FinishPlaneIntersection(first, second, true, PlanePlaneIntersectionKind.Segment, [start, end], tolerance);
        }

        var clean = new List<PlaneWindowVertex>();
        foreach (var vertex in polygon)
            if (clean.All(prior => Along(prior, vertex).Length > roundoff))
                clean.Add(vertex);
        // Removing a redundant vertex can expose a second collinear neighbor.
        for (var i = 0; i < clean.Count && clean.Count > 3;)
        {
            var previous = clean[(i + clean.Count - 1) % clean.Count];
            var next = clean[(i + 1) % clean.Count];
            var across = Along(previous, next);
            var travel = Along(previous, clean[i]);
            if (across.TryNormalizeDirection(out var tangent) &&
                travel.Cross(tangent).Length <= roundoff &&
                travel.Dot(tangent) >= 0 && travel.Dot(tangent) <= across.Length)
            {
                clean.RemoveAt(i);
                i = Math.Max(0, i - 1);
            }
            else
                i++;
        }
        var vertices = clean.Select(Sample).ToArray();
        if (vertices.Length < 3 || vertices.Select(vertex => vertex.Point).Distinct().Count() != vertices.Length)
            throw new ArithmeticException("The common plane region collapses at the available coordinate precision.");
        return FinishPlaneIntersection(first, second, true, PlanePlaneIntersectionKind.Region, vertices, tolerance);

        PlaneWindowVertex Vertex(Point2d uv)
        {
            var secondUv = new Point2d(
                Math.FusedMultiplyAdd(uInSecond.X, uv.X, Math.FusedMultiplyAdd(vInSecond.X, uv.Y, middleInSecond.X)),
                Math.FusedMultiplyAdd(uInSecond.Y, uv.X, Math.FusedMultiplyAdd(vInSecond.Y, uv.Y, middleInSecond.Y)));
            if (!double.IsFinite(secondUv.X) || !double.IsFinite(secondUv.Y))
                throw new ArithmeticException("A projected rectangle corner cannot be represented.");
            return new(uv, secondUv);
        }

        Vector3d Along(PlaneWindowVertex a, PlaneWindowVertex b) =>
            first.Displacement(b.First.X - a.First.X, b.First.Y - a.First.Y);

        SurfaceIntersectionSample Sample(PlaneWindowVertex vertex) => MakePlaneSample(first, second, vertex.First, vertex.Second);
    }

    private static List<PlaneWindowVertex> ClipPlanePolygon(List<PlaneWindowVertex> polygon, ParameterInterval interval,
        bool alongU, bool lower)
    {
        if (polygon.Count == 0)
            return polygon;
        var bound = lower ? interval.Min : interval.Max;
        var result = new List<PlaneWindowVertex>(polygon.Count + 1);
        var previous = polygon[^1];
        var before = ReadDistance(ref previous);
        foreach (var value in polygon)
        {
            var current = value;
            var after = ReadDistance(ref current);
            if (before < 0 && after > 0 || before > 0 && after < 0)
            {
                var magnitude = Math.Max(Math.Abs(before), Math.Abs(after));
                var a = Math.Abs(before) / magnitude;
                var b = Math.Abs(after) / magnitude;
                var t = a / (a + b);
                result.Add(new(Interpolate(previous.First, current.First, t),
                    AtBound(Interpolate(previous.Second, current.Second, t))));
            }
            if (after >= 0)
                result.Add(current);
            previous = current;
            before = after;
        }
        return result;

        double ReadDistance(ref PlaneWindowVertex vertex)
        {
            var coordinate = alongU ? vertex.Second.X : vertex.Second.Y;
            var distance = lower ? coordinate - bound : bound - coordinate;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("A projected plane boundary distance exceeds the finite range.");
            if (Math.Abs(distance) > PlaneClipRoundoff * Math.Max(interval.Length, Math.Max(Math.Abs(coordinate), Math.Abs(bound))))
                return distance;
            vertex = vertex with { Second = AtBound(vertex.Second) };
            return 0;
        }

        Point2d AtBound(Point2d point) => alongU ? new(bound, point.Y) : new(point.X, bound);

        static Point2d Interpolate(Point2d a, Point2d b, double t) =>
            new(Blend(a.X, b.X, t), Blend(a.Y, b.Y, t));

        static double Blend(double a, double b, double t) =>
            Math.Sign(a) == Math.Sign(b) ? Math.FusedMultiplyAdd(t, b - a, a) : (1 - t) * a + t * b;
    }
}
