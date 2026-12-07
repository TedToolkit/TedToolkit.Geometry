// Adapts poly_loop, point_vertex and loop_plane in SolidCore's solidcore-step/src/topology.rs. See NOTICE.

using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private FaceBoundaryUse[] ReadPolyLoop(StepEntity loop, bool reversed, StepFaceTopology topology, int remaining)
    {
        var members = ReadList(loop.Id, loop.Parameters.ElementAtOrDefault(1), "polygon points");
        var polygon = new List<ulong>(Math.Min(members.Length, remaining + 1));
        foreach (var member in members)
        {
            var id = Reference(loop.Id, member, "polygon point");
            if (polygon.Count > 0 && polygon[^1] == id)
                continue;
            polygon.Add(id);
            if (polygon.Count > remaining + 1)
                throw new StepGeometryException(loop.Id, "The face has an oversized polygon loop.");
        }
        if (polygon.Count > 1 && polygon[0] == polygon[^1])
            polygon.RemoveAt(polygon.Count - 1);
        if (polygon.Count < 3 || polygon.Count > remaining)
            throw new StepGeometryException(loop.Id, "A polygon loop requires at least three points within the face boundary budget.");

        var points = polygon.Select(id => new StepVertex(id, ReadPoint(id))).ToArray();
        var tolerance = GetFaceTolerance(loop.Id);
        var uses = new FaceBoundaryUse[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var from = reversed ? (points.Length - i) % points.Length : i;
            var to = reversed ? (from + points.Length - 1) % points.Length : (from + 1) % points.Length;
            uses[i] = topology.IndexPolygonEdge(loop.Id, points[from], points[to], tolerance);
        }
        return uses;
    }

    private PlanarSurface3d InferFacePlane(ulong id, StepFaceBounds bounds, StepFaceTopology topology)
    {
        var boundaries = bounds.Edges;
        if (boundaries.Count == 0)
            throw new StepGeometryException(id, "A face without an explicit surface requires an edge or polygon loop.");
        var spatial = SpatialFaceUses(ToParameterUses(boundaries), topology);
        var outer = bounds.HasOuterEdge ? 0 : FindLargestPlanarLoop(spatial);
        var samples = SamplePlanarBoundary(spatial[outer]);
        var origin = samples[0];
        var (normal, _) = PlanarAreaNormal(samples);
        if (!normal.TryNormalizeDirection(out var z))
            throw new StepGeometryException(id, "The face boundary does not span a plane.");

        var tolerance = GetFaceTolerance(id);
        if (samples.Any(point => Math.Abs(point.OffsetFrom(origin).Dot(z)) > tolerance))
            throw new StepGeometryException(id, "The face boundary is nonplanar within the distance uncertainty.");
        var farthest = samples.MaxBy(point => point.OffsetFrom(origin).Length);
        var direction = farthest.OffsetFrom(origin);
        var tangent = direction.Subtract(z.Scale(direction.Dot(z)));
        if (!tangent.TryNormalizeDirection(out var x))
            throw new StepGeometryException(id, "The face boundary does not span a usable plane.");
        (boundaries[0], boundaries[outer]) = (boundaries[outer], boundaries[0]);
        return new(origin, x, z.Cross(x));
    }

    private static int FindLargestPlanarLoop(IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops)
    {
        var largest = 0;
        var best = default(ScaledNumber);
        for (var i = 0; i < loops.Count; i++)
        {
            var (normal, scale) = PlanarAreaNormal(SamplePlanarBoundary(loops[i]));
            var length = ScaledNumber.From(scale);
            var score = ScaledNumber.From(normal.Length).Multiply(length).Multiply(length);
            if (score.MagnitudeWithin(best))
                continue;
            largest = i;
            best = score;
        }
        return largest;
    }

    private static Point3d[] SamplePlanarBoundary(IReadOnlyList<SurfaceBoundaryEdge> boundary)
    {
        var points = new List<Point3d>(boundary.Count);
        foreach (var edge in boundary)
        {
            var sampleCount = edge.Curve is LineSegment3d ? 1 : 8;
            for (var i = 0; i < sampleCount; i++)
            {
                var fraction = i / (double)sampleCount;
                var t = edge.Interval.Evaluate(edge.IsReversed ? 1 - fraction : fraction);
                points.Add(edge.Curve.Evaluate(t, edge.IsReversed ? SplineKnotSide.Left : SplineKnotSide.Right));
            }
        }
        return [.. points];
    }

    private static (Vector3d Normal, double Scale) PlanarAreaNormal(Point3d[] points)
    {
        var origin = points[0];
        var scale = points.Max(point => point.OffsetFrom(origin).MaximumMagnitude);
        if (!(scale > 0 && double.IsFinite(scale)))
            return default;
        var normal = default(Vector3d);
        var previous = points[^1].OffsetFrom(origin).Divide(scale);
        foreach (var point in points)
        {
            var next = point.OffsetFrom(origin).Divide(scale);
            normal = normal.Add(previous.Cross(next));
            previous = next;
        }
        return (normal, scale);
    }
}
