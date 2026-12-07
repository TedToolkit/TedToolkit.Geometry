namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class BilinearChamferCornerFanTests
{
    private const double Tolerance = 1e-8;

    /// <summary>Checks the five- and six-sided native patch fans and their independently integrated volumes.</summary>
    [Test]
    [Arguments(5, false)]
    [Arguments(5, true)]
    [Arguments(6, false)]
    [Arguments(6, true)]
    public async Task Should_close_the_native_five_or_six_chamfers_with_one_quad_per_crossing(int count, bool moved)
    {
        var frame = moved ? Frame3d.Identity.Rotate(new(1, 2, 3), .57).Translate(new(17, -11, 5)) : Frame3d.Identity;
        double[] offsets = count == 5 ? [1, 2, 1.5, 2.5, 1] : [1, 2, 1.5, 2.5, 1, 2];
        var basis = ReadRegularBase(count);
        var oracle = ReadNativeFan(basis, offsets);
        var (source, tip, chamfers) = BuildPyramid(basis, frame, offsets);
        if (moved)
            Array.Reverse(chamfers);

        // wr697_ball_corner.rs::five_and_six_chamfers_at_an_apex_are_bilinear_quadrilaterals.
        await Assert.That(oracle.Volume).IsEqualTo(count == 5 ? 771.1342754128 : 850.3378387820).Within(Tolerance);
        await Assert.That(source.TryInsertBilinearChamferCornerFan(tip, chamfers, out var result, out var patches, Tolerance)).IsTrue();
        var body = result!;
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3 * count + 1, 7 * count, 4 * count + 1));
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(oracle.Volume).Within(Tolerance);
        await Assert.That(patches.Length).IsEqualTo(count);

        var center = frame.ToWorld(oracle.Center);
        var crossings = Array.ConvertAll(oracle.Crossings, point => frame.ToWorld(point));
        var middles = Array.ConvertAll(oracle.Middles, point => frame.ToWorld(point));
        var patchAtCrossing = new BrepFaceId?[count];
        foreach (var id in patches)
        {
            var face = body.GetFace(id);
            var surface = face.Surface;
            await Assert.That((surface.DegreeU, surface.DegreeV)).IsEqualTo((1, 1));
            await Assert.That(surface.DomainU).IsEqualTo((0d, 1d));
            await Assert.That(surface.DomainV).IsEqualTo((0d, 1d));
            await Assert.That(face.Loops.Length).IsEqualTo(1);
            var loop = body.GetLoop(face.Loops[0]);
            await Assert.That(loop.TrimCount).IsEqualTo(4);
            await Assert.That(loop.Edges.ToArray().All(use => use.UvCurve is BSplineCurve2d
                { Degree: 1, ControlPoints.Length: 2, DomainStart: 0, DomainEnd: 1 })).IsTrue();
            var crossing = surface.Evaluate(1, 1);
            var index = Array.FindIndex(crossings, point => IsNear(point, crossing));
            await Assert.That(index).IsGreaterThanOrEqualTo(0);
            await Assert.That(patchAtCrossing[index]).IsNull();
            patchAtCrossing[index] = id;
            await Assert.That(IsNear(surface.Evaluate(0, 0), center)).IsTrue();
            await Assert.That(IsNear(surface.Evaluate(1, 0), middles[(index + count - 1) % count])).IsTrue();
            await Assert.That(IsNear(surface.Evaluate(0, 1), middles[index])).IsTrue();
        }

        for (var i = 0; i < count; i++)
        {
            var next = (i + 1) % count;
            var firstPatch = patchAtCrossing[i]!.Value;
            var secondPatch = patchAtCrossing[next]!.Value;
            var spoke = await ReadStraightJoin(center, middles[i]);
            await Assert.That(spoke.AsSpan().Contains(firstPatch) && spoke.AsSpan().Contains(secondPatch)).IsTrue();

            var firstHalf = await ReadStraightJoin(crossings[i], middles[i]);
            var secondHalf = await ReadStraightJoin(middles[i], crossings[next]);
            await Assert.That(firstHalf.AsSpan().Contains(firstPatch) && secondHalf.AsSpan().Contains(secondPatch)).IsTrue();
            var bevel = firstHalf.Single(id => id != firstPatch);
            await Assert.That(secondHalf.Single(id => id != secondPatch)).IsEqualTo(bevel);
            await Assert.That(patches.Contains(bevel)).IsFalse();
            await Assert.That(FindEdges(crossings[i], crossings[next])).IsEmpty();
        }
        await Assert.That(source.Faces.Length).IsEqualTo(count + 1);
        await Assert.That(source.GetVertex(tip).Point).IsEqualTo(frame.ToWorld(new Point3d(0, 0, 10)));

        BrepEdgeId[] FindEdges(Point3d a, Point3d b) =>
            Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Where(id =>
            {
                var edge = body.GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    return false;
                var p = body.GetVertex(start).Point;
                var q = body.GetVertex(end).Point;
                return IsNear(a, p) && IsNear(b, q) || IsNear(a, q) && IsNear(b, p);
            }).ToArray();

        async Task<BrepFaceId[]> ReadStraightJoin(Point3d a, Point3d b)
        {
            var edges = FindEdges(a, b);
            await Assert.That(edges.Length).IsEqualTo(1);
            var edge = body.GetEdge(edges[0]);
            var forward = IsNear(body.GetVertex(edge.StartVertex!.Value).Point, a);
            var at = edge.Curve.Evaluate(edge.Interval.Evaluate(forward ? .25 : .75));
            await Assert.That(IsNear(at, a.Along(b.OffsetFrom(a), .25))).IsTrue();
            var uses = body.GetRadialEdgeUses(edges[0]).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            return Array.ConvertAll(uses, use => use.Face);
        }
    }

    /// <summary>Refuses genuine nonincident bevel overlap, coplanar crossings, and an incomplete fan.</summary>
    [Test]
    [Arguments(5, 4d)]
    [Arguments(6, 5d)]
    public async Task Should_refuse_an_overlapping_coplanar_or_incomplete_fan(int count, double largeOffset)
    {
        var basis = ReadRegularBase(count);
        var offsets = Enumerable.Repeat(1d, count).ToArray();
        offsets[0] = largeOffset;
        var oracle = ReadNativeFan(basis, offsets);
        // The first bevel passes the crossing between bevels 1 and 2, as in chamfer.rs::corner_patch.
        var excess = oracle.FirstBevel.Normal.Dot(oracle.Crossings[2].OffsetFrom(default)) - oracle.FirstBevel.Level;
        await Assert.That(excess).IsGreaterThan(.08);
        var (source, tip, chamfers) = BuildPyramid(basis, Frame3d.Identity, offsets);
        await Assert.That(source.TryInsertBilinearChamferCornerFan(tip, chamfers, out var overlapping, out var overlapFaces)).IsFalse();
        await Assert.That(overlapping).IsNull();
        await Assert.That(overlapFaces).IsEmpty();

        var (_, _, planar) = BuildPyramid(basis, Frame3d.Identity, Enumerable.Repeat(1d, count).ToArray());
        await Assert.That(source.TryInsertBilinearChamferCornerFan(tip, planar, out var coplanar, out _)).IsFalse();
        await Assert.That(coplanar).IsNull();
        await Assert.That(source.TryInsertBilinearChamferCornerFan(tip, chamfers.AsSpan(0, count - 1), out var incomplete, out _)).IsFalse();
        await Assert.That(incomplete).IsNull();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
    }

    private static Point3d[] ReadRegularBase(int count)
    {
        var points = new Point3d[count];
        for (var i = 0; i < points.Length; i++)
        {
            var (sin, cos) = Math.SinCos(Math.Tau * i / count);
            points[i] = new(10 * cos, 10 * sin, 0);
        }
        return points;
    }

    private static (Brep Source, BrepVertexId Tip, BrepEdgeChamfer[] Chamfers) BuildPyramid(Point3d[] basis,
        Frame3d frame, double[] offsets)
    {
        var feet = Array.ConvertAll(basis, point => frame.ToWorld(point));
        var apex = frame.ToWorld(new Point3d(0, 0, 10));
        var sections = feet.Select((point, i) => new LineSegment3d(point, feet[(i + 1) % feet.Length])).ToArray();
        var source = BrepPrimitives.CreateLoftToPoint(sections, apex);
        var vertices = source.Vertices.ToArray();
        BrepVertexId tip = new(Array.FindIndex(vertices, vertex => IsNear(vertex.Point, apex)));
        var edges = source.Edges.ToArray();
        var chamfers = feet.Select((point, i) =>
        {
            BrepVertexId end = new(Array.FindIndex(vertices, vertex => IsNear(vertex.Point, point)));
            var id = Array.FindIndex(edges, edge => edge.StartVertex == tip && edge.EndVertex == end ||
                                                    edge.EndVertex == tip && edge.StartVertex == end);
            return new BrepEdgeChamfer(new(id), offsets[i]);
        }).ToArray();
        return (source, tip, chamfers);
    }

    private static ChamferFanOracle ReadNativeFan(Point3d[] basis, double[] offsets)
    {
        // The planes and signed tetrahedra below use the native regression's analytic oracle.
        // The bilinear quad contributes the mean of its two oriented triangle fans.
        var count = basis.Length;
        var apex = new Point3d(0, 0, 10);
        var inside = new Point3d(0, 0, 2);
        var walls = basis.Select((point, i) =>
        {
            var previous = basis[(i + count - 1) % count];
            var normal = Unit(previous.OffsetFrom(apex).Cross(point.OffsetFrom(apex)));
            return new OraclePlane(normal, apex.GetSignedProjection(default, normal));
        }).ToArray();
        var bevels = basis.Select((point, i) =>
        {
            var next = (i + 1) % count;
            var previous = (i + count - 1) % count;
            var axis = Unit(point.OffsetFrom(apex));
            var cosine = -walls[i].Normal.Dot(walls[next].Normal);
            var setback = offsets[i] * (1 + cosine) / Math.Sqrt(1 - cosine * cosine);
            var a = apex.Along(Into(walls[i].Normal, axis, basis[previous]), setback);
            var b = apex.Along(Into(walls[next].Normal, axis, basis[next]), setback);
            var normal = Unit(b.OffsetFrom(a).Cross(axis));
            if (apex.OffsetFrom(a).Dot(normal) < 0)
                normal = normal.Scale(-1);
            return new OraclePlane(normal, a.GetSignedProjection(default, normal));
        }).ToArray();
        var crossings = Enumerable.Range(0, count).Select(i => Intersect(walls[i], bevels[(i + count - 1) % count], bevels[i])).ToArray();
        var center = new Point3d(crossings.Average(point => point.X), crossings.Average(point => point.Y), crossings.Average(point => point.Z));
        var middles = crossings.Select((point, i) => point.Along(crossings[(i + 1) % count].OffsetFrom(point), .5)).ToArray();
        var basePlane = new OraclePlane(new(0, 0, 1), 0);
        var start = Enumerable.Range(0, count).Select(i => Intersect(basePlane, bevels[i], walls[i])).ToArray();
        var end = Enumerable.Range(0, count).Select(i => Intersect(basePlane, bevels[i], walls[(i + 1) % count])).ToArray();
        var rim = Enumerable.Range(0, count).SelectMany(i => new[] { start[i], end[i] }).ToArray();
        var volume = PolygonVolume(rim);
        for (var i = 0; i < count; i++)
        {
            var previous = (i + count - 1) % count;
            var next = (i + 1) % count;
            volume += PolygonVolume([end[previous], start[i], crossings[i]]);
            volume += PolygonVolume([start[i], end[i], crossings[next], crossings[i]]);
            var first = Tetrahedron(center, middles[previous], crossings[i]) + Tetrahedron(center, crossings[i], middles[i]);
            var second = Tetrahedron(center, middles[previous], middles[i]) + Tetrahedron(middles[previous], crossings[i], middles[i]);
            volume += Math.Sign(first) * (first + second) / 2;
        }
        return new(crossings, middles, center, volume, bevels[0]);

        Vector3d Into(Vector3d support, Vector3d axis, Point3d other)
        {
            var across = Unit(support.Cross(axis));
            return across.Dot(other.OffsetFrom(apex)) > 0 ? across : across.Scale(-1);
        }

        double Tetrahedron(Point3d a, Point3d b, Point3d c) =>
            a.OffsetFrom(inside).Dot(b.OffsetFrom(inside).Cross(c.OffsetFrom(inside))) / 6;

        double PolygonVolume(Point3d[] polygon) => Math.Abs(Enumerable.Range(1, polygon.Length - 2)
            .Sum(i => Tetrahedron(polygon[0], polygon[i], polygon[i + 1])));
    }

    private static Point3d Intersect(OraclePlane a, OraclePlane b, OraclePlane c)
    {
        var first = b.Normal.Cross(c.Normal);
        var second = c.Normal.Cross(a.Normal);
        var third = a.Normal.Cross(b.Normal);
        var determinant = a.Normal.Dot(first);
        return first.Scale(a.Level).Add(second.Scale(b.Level)).Add(third.Scale(c.Level)).Divide(determinant).AsPoint();
    }

    private static Vector3d Unit(Vector3d vector) => vector.Divide(vector.Length);

    private static bool IsNear(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= Tolerance;

    private readonly record struct OraclePlane(Vector3d Normal, double Level);

    private sealed record ChamferFanOracle(Point3d[] Crossings, Point3d[] Middles, Point3d Center, double Volume, OraclePlane FirstBevel);
}
