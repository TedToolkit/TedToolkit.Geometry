using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepVertexFanTests
{
    private const string Fixture = "vertex_fans";
    private const string Override = "TEDTOOLKIT_VERTEX_FANS_REFERENCE";

    [Test]
    public async Task Should_split_and_rejoin_opposite_octant_fans_without_changing_the_enclosed_solid()
    {
        var (source, native) = await SolidCoreReference.ReadRecord(Fixture, Override, "opposite-octants-record");
        var body = BrepConverter.ToKernel(SolidCoreBrepReference.Read(source));
        var id = FindVertex(body, default);
        var expected = native["opposite-octants"];
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(IncidentEnds(body, id).Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.GetVolume()).IsEqualTo(expected[2]).Within(1e-8);

        var split = body.SplitVertexByFans(id, out var vertices);
        await Assert.That(vertices.Count).IsEqualTo((int)expected[3]);
        var child = vertices.Single();
        await Assert.That(child.Index).IsEqualTo(body.Vertices.Length);
        await Assert.That(split.Vertices.Length).IsEqualTo((int)expected[4]);
        await Assert.That(split.GetVolume()).IsEqualTo(expected[5]).Within(1e-8);
        await Assert.That(split.GetVertex(child).Point).IsEqualTo(split.GetVertex(id).Point);
        await Assert.That(split.GetVertex(child).Tolerance == split.GetVertex(id).Tolerance).IsEqualTo(expected[6] == 1);
        await Assert.That(split.CheckTopology()).IsEmpty();
        await Assert.That(split.IsManifoldSolid).IsTrue();

        var first = Flatten(IncidentEnds(split, id));
        var second = Flatten(IncidentEnds(split, child));
        if (first[0] > second[0])
            (first, second) = (second, first);
        await SurfaceControlNetEditTests.CheckValues(first, native["fan-0"], 0);
        await SurfaceControlNetEditTests.CheckValues(second, native["fan-1"], 0);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[0]);
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var sameCycle = split.GetRadialEdgeUses(new(i)).SequenceEqual(body.GetRadialEdgeUses(new(i)));
            await Assert.That(sameCycle).IsTrue();
        }

        var portable = JsonSerializer.Serialize(BrepConverter.ToRecord(split));
        var restored = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(portable)!, validateTopology: true);
        await Assert.That(restored.SplitVertexByFans(id, out var splitAgain) == restored && splitAgain.Count == 0 &&
                          restored.SplitVertexByFans(child, out splitAgain) == restored && splitAgain.Count == 0)
            .IsEqualTo(expected[7] == 1);
        await Assert.That(restored.TryJoinVertexFans(id, child, out var joined, out var survivor)).IsTrue();
        await Assert.That(survivor).IsEqualTo(id);
        await Assert.That(joined.Vertices.Length).IsEqualTo((int)expected[8]);
        await Assert.That(IncidentEnds(joined, survivor).Length).IsEqualTo((int)expected[9]);
        await Assert.That(joined.GetVolume()).IsEqualTo(expected[10]).Within(1e-8);
        await Assert.That(joined.CheckTopology()).IsEmpty();
    }

    [Test]
    public async Task Should_keep_a_box_corner_and_refuse_duplicate_or_separate_vertices()
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Override))["cube"];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var origin = FindVertex(box, default);
        var adjacent = FindVertex(box, new(1, 0, 0));
        var far = FindVertex(box, new(1, 1, 1));
        await Assert.That(box.SplitVertexByFans(origin, out var created) == box).IsTrue();
        await Assert.That(created.Count).IsEqualTo((int)native[0]);
        await Assert.That(IncidentEnds(box, origin).Length).IsEqualTo((int)native[1]);
        foreach (var (other, index) in new[] { (adjacent, 2), (origin, 3), (far, 4) })
        {
            await Assert.That(box.TryJoinVertexFans(origin, other, out var unchanged, out _)).IsEqualTo(native[index] == 0);
            await Assert.That(unchanged == box).IsTrue();
        }
    }

    [Test]
    public async Task Should_leave_wires_intact_and_remap_vertex_references_after_compaction()
    {
        var first = new BrepVertexId(0);
        var survivor = new BrepVertexId(1);
        var tip = new BrepVertexId(2);
        var edge = new BrepEdgeId(0);
        var curve = new LineSegment3d(new(.125, 0, 0), new(1, 0, 0));
        var source = new Brep(
            [new(default) { Tolerance = .125 }, new(new(.125, 0, 0)), new(new(1, 0, 0)) { Tolerance = .875 }],
            [new(curve, new(0, 1), survivor, tip)], [], [],
            [new(new(0), [], vertex: first, wireEdges: null), new(new(0), [], [edge])],
            [new(true, [new(0), new(1)])]);

        await Assert.That(source.SplitVertexByFans(survivor, out var created) == source).IsTrue();
        await Assert.That(created).IsEmpty();
        await Assert.That(source.TryJoinVertexFans(survivor, tip, out var unchanged, out _)).IsFalse();
        await Assert.That(unchanged == source).IsTrue();
        await Assert.That(source.TryJoinVertexFans(survivor, first, out var joined, out var resultId)).IsTrue();
        await Assert.That(resultId).IsEqualTo(first);
        await Assert.That(joined.GetVertex(resultId).Point).IsEqualTo(source.GetVertex(survivor).Point);
        await Assert.That(joined.GetVertex(resultId).Tolerance).IsEqualTo(0);
        await Assert.That(joined.GetEdge(edge).StartVertex).IsEqualTo(resultId);
        await Assert.That(joined.GetEdge(edge).EndVertex).IsEqualTo(new BrepVertexId(1));
        await Assert.That(joined.GetShell(new(0)).Vertex).IsEqualTo(resultId);
    }

    private static BrepVertexId FindVertex(Brep body, Point3d point)
    {
        var vertices = body.Vertices;
        for (var i = 0; i < vertices.Length; i++)
            if (vertices[i].Point == point)
                return new(i);
        throw new InvalidOperationException("The fixture does not contain the required vertex.");
    }

    private static Point3d[] IncidentEnds(Brep body, BrepVertexId id)
    {
        var ends = new List<Point3d>();
        foreach (var edge in body.Edges)
        {
            var other = edge.StartVertex == id ? edge.EndVertex : edge.EndVertex == id ? edge.StartVertex : null;
            if (other is { } vertex)
                ends.Add(body.GetVertex(vertex).Point);
        }

        return ends.OrderBy(p => p.X).ThenBy(p => p.Y).ThenBy(p => p.Z).ToArray();
    }

    private static double[] Flatten(Point3d[] points) =>
        points.SelectMany(point => new[] { point.X, point.Y, point.Z }).ToArray();
}

