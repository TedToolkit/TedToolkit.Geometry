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
        if (bounds.InferredPolygonPlane is { } polygonPlane)
            return polygonPlane;
        if (boundaries.Count == 1 && bounds.StraightEdgeClockCount == boundaries[0].Length &&
            ReadImplicitStraightEdgePlane(id, boundaries[0], topology) is { } straightEdgePlane)
            return straightEdgePlane;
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

    private PlanarSurface3d? ReadImplicitPolygonPlane(ulong id, FaceBoundaryUse[] boundary, StepFaceTopology topology,
        bool preserveChart)
    {
        foreach (var use in boundary)
        {
            var edge = topology.Modeled[use.Edge];
            if (edge.Curve is not LineSegment3d || edge.Interval.Min != 0 || edge.Interval.Max != 1)
                return null;
        }
        return ReadImplicitPlaneFromSamples(id, SamplePolygon(), preserveChart);

        IEnumerable<Point3d> SamplePolygon()
        {
            foreach (var use in boundary)
            {
                var line = (LineSegment3d)topology.Modeled[use.Edge].Curve;
                var direction = line.End.OffsetFrom(line.Start);
                for (var i = 0; i < 8; i++)
                {
                    var fraction = i / 8d;
                    yield return line.Start.Along(direction, use.IsReversed ? 1 - fraction : fraction);
                }
            }
        }
    }

    private PlanarSurface3d? ReadImplicitStraightEdgePlane(ulong id, FaceBoundaryUse[] boundary, StepFaceTopology topology)
    {
        var clocks = new (Point3d Start, Vector3d Delta, double Span, bool Reversed)[boundary.Length];
        Point3d? first = null;
        var previousEnd = default(Point3d);
        for (var i = 0; i < boundary.Length; i++)
        {
            var use = boundary[i];
            if (use.SourceEdge is not { } source || ReadEdge(source) is not { Curve: LineSegment3d segment, LineForm: { } form } edge)
                return null;
            var modeled = topology.Modeled[use.Edge];
            if (modeled.Curve is not LineSegment3d held || modeled.Interval.Min != 0 || modeled.Interval.Max != 1 ||
                held.Start != segment.Start || held.End != segment.End)
                return null;

            var topologyEdge = ReadData(() => _geometryRecords.ReadTopologyEdge(source));
            if (ReadImplicitEdgeLine(topologyEdge.CurveId) is not { } line)
                return null;

            var delta = form.UnitParameterEnd.OffsetFrom(form.Start);
            if (segment.Start != edge.Start.Point || segment.End != edge.End.Point ||
                form.Start != segment.Start || !MatchesMappedLineClock(line, segment, form.UnitParameterEnd, form.ParameterSpan) ||
                form.Start.Along(delta, form.ParameterSpan) != segment.End)
                return null;
            var loopStart = use.IsReversed ? segment.End : segment.Start;
            if (first.HasValue && loopStart != previousEnd)
                return null;
            first ??= loopStart;
            previousEnd = use.IsReversed ? segment.Start : segment.End;
            clocks[i] = (form.Start, delta, form.ParameterSpan, use.IsReversed);
        }
        return first == previousEnd ? ReadImplicitPlaneFromSamples(id, SampleEdges(), preserveChart: true) : null;

        IEnumerable<Point3d> SampleEdges()
        {
            foreach (var (start, delta, span, reversed) in clocks)
                for (var i = 0; i < 8; i++)
                {
                    var offset = span * (i / 8d);
                    yield return start.Along(delta, reversed ? span - offset : offset);
                }
        }
    }

    private StepAnalyticCurveRecord.Line? ReadImplicitEdgeLine(ulong id)
    {
        var support = RequireEntity(id);
        // Native edge_geometry takes the trim's basis. The EDGE_CURVE vertices and oriented use set the clock and traversal.
        for (var depth = 0; depth < MaxEdgeDepth && support is { Name: "TRIMMED_CURVE", Records.Length: 1 }; depth++)
            support = RequireEntity(ReferenceAt(support, 1, "edge basis curve"));
        return support is { Name: "LINE", Records.Length: 1 }
            ? ReadData(() => _geometryRecords.ReadAnalyticCurve(support.Id)) as StepAnalyticCurveRecord.Line
            : null;
    }

    private static bool MatchesMappedLineClock(StepAnalyticCurveRecord.Line line, LineSegment3d segment,
        Point3d unitParameterEnd, double span)
    {
        // Replay direction_scaled and vector_scaled before topology::map_edge. The unit scale precedes
        // the magnitude per component, and the native reader normalizes the resulting vector again.
        var ratios = CoordinateConversion.ReadVector(line.Vector.Orientation);
        var length = Math.Sqrt(ratios.LengthSquared);
        var units = line.Vector.Scale;
        if (!(length > 1e-12 && double.IsFinite(length)) || units.X != units.Y || units.X != units.Z)
            return false;
        var vector = ratios.Scale(1 / length).Scale(units.X).Scale(line.Vector.Magnitude);
        var speed = Math.Sqrt(vector.LengthSquared);
        if (!(speed > 0 && double.IsFinite(speed)))
            return false;
        var direction = vector.Scale(1 / speed);
        var origin = CoordinateConversion.Read(line.Origin);
        var lo = segment.Start.OffsetFrom(origin).Dot(direction) / speed;
        var hi = segment.End.OffsetFrom(origin).Dot(direction) / speed;
        if (!(double.IsFinite(span) && hi - lo == span &&
            span * speed > 1e-12 * (1 + Math.Max(Math.Abs(lo), Math.Abs(hi)) * speed)))
            return false;

        // Keep the existing inference if either native projected basis point or the active clock differs.
        var start = origin.Along(direction, lo * speed);
        return start == segment.Start && start.Along(direction, speed) == unitParameterEnd;
    }

    private PlanarSurface3d? ReadImplicitPlaneFromSamples(ulong id, IEnumerable<Point3d> samples, bool preserveChart)
    {
        // SolidCore's loop_plane tests the raw Newell vector in square millimeters before normalizing.
        Point3d? origin = null;
        var previous = default(Vector3d);
        var normal = default(Vector3d);
        var farthest = default(Vector3d);
        var farthestDistance = 0d;
        foreach (var point in samples)
        {
            origin ??= point;
            var next = point.OffsetFrom(origin.Value);
            normal = normal.Add(previous.Cross(next));
            previous = next;
            if (!preserveChart)
                continue;
            // Native max_by keeps the last maximum of sqrt(dot) in the directed sample order.
            var distance = Math.Sqrt(next.LengthSquared);
            if (distance >= farthestDistance)
                (farthest, farthestDistance) = (next, distance);
        }
        // The omitted closing contribution is the cross product with the zero vector at the origin.
        var length = Math.Sqrt(normal.LengthSquared);
        if (!(length > 1e-9 && double.IsFinite(length)) || origin is not { } first)
            throw new StepGeometryException(id, "The face boundary does not span a plane.");
        if (!preserveChart)
            return null;
        var z = normal.Divide(length);
        var tolerance = GetFaceTolerance(id);
        foreach (var sample in samples)
            if (Math.Abs(sample.OffsetFrom(first).Dot(z)) > tolerance)
                throw new StepGeometryException(id, "The face boundary is nonplanar within the distance uncertainty.");
        var tangent = farthest.Subtract(z.Scale(farthest.Dot(z)));
        var tangentLength = Math.Sqrt(tangent.LengthSquared);
        if (!(tangentLength > 1e-9 && double.IsFinite(tangentLength)))
            throw new StepGeometryException(id, "The face boundary does not span a usable plane.");
        var x = tangent.Divide(tangentLength);
        return new(first, x, z.Cross(x));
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
