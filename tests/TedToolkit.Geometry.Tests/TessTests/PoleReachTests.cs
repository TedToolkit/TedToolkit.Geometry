using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PoleReachTests
{
    [Test]
    public async Task Should_preserve_vertex_tolerance_through_record_json_copy_and_spatial_scaling()
    {
        const double tolerance = 2e-5;
        var original = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3));
        var legacy = JsonSerializer.Serialize(original);
        await Assert.That(legacy.Contains("\"Tolerance\"", StringComparison.Ordinal)).IsFalse();
        var oldBody = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(legacy)!);
        await Assert.That(oldBody.GetVertex(new(0)).Tolerance).IsEqualTo(0);

        var record = original with { Vertices = original.Vertices.SetItem(0, original.Vertices[0] with { Tolerance = tolerance }) };
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.GetVertex(new(0)).Tolerance).IsEqualTo(tolerance);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body.Copy()))).IsEqualTo(json);
        await Assert.That(body.Translate(new(4, 5, 6)).GetVertex(new(0)).Tolerance).IsEqualTo(tolerance);
        await Assert.That(body.Scale(new(-2, 5, 3)).GetVertex(new(0)).Tolerance).IsEqualTo(5 * tolerance).Within(1e-18);

        foreach (var invalid in new[] { -tolerance, double.NaN, double.PositiveInfinity })
        {
            var broken = record with { Vertices = record.Vertices.SetItem(0, record.Vertices[0] with { Tolerance = invalid }) };
            await Assert.That(() => BrepConverter.ToKernel(broken)).Throws<ArgumentException>();
        }
    }

    [Test]
    public async Task Should_extend_the_sliver_cap_using_the_pole_vertex_tolerance_limited_by_chord()
    {
        var native = await ReadSolidCore();
        var record = SliverFace(native);
        var surface = BrepConverter.ToKernel(record).GetFace(new(0)).Surface;
        var tolerance = record.Vertices[2].Tolerance;
        var classifications = native["sliver-chart"][12..];
        await Assert.That(classifications.SequenceEqual(new double[] { 0, 0, 1, 0, 1, 1 })).IsTrue();

        await Assert.That(RingHeight([], .01)).IsEqualTo(.875);
        await Assert.That(RingHeight([(new(0, 0), tolerance)], .01)).IsEqualTo(.875);
        await Assert.That(RingHeight([(new(0, 1), tolerance)], .01)).IsEqualTo(.5);
        await Assert.That(RingHeight([(new(0, 1), tolerance)], 1e-6)).IsEqualTo(.875);

        double RingHeight(IReadOnlyList<(Point2d, double)> candidates, double chord)
        {
            List<Point2d> uv = [new(0, 0), new(1, 0), new(1, .5), new(1, .875), new(1, 1),
                new(0, 1), new(0, .875), new(0, .5)];
            var held = uv.Select(p => surface.Evaluate(p.X, p.Y)).ToArray();
            var cap = PoleCapLayout.TryCreate(surface, uv, held, [[0, 1, 2, 3, 4, 5, 6, 7]],
                Math.PI / 6, chord, 1, 64, requestSplit: null, poleCandidates: candidates)!;
            return cap.RingSides.Keys.SelectMany(side => new[] { uv[side.A].Y, uv[side.B].Y }).Distinct().Single();
        }
    }

    [Test]
    public async Task Should_mesh_the_pinned_thin_sliver_with_winding_and_all_boundary_spans()
    {
        var native = await ReadSolidCore();
        var record = SliverFace(native);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var options = new BrepTessellationOptions(.01, maximumEdgeLength: .13)
        {
            MinimumTriangleAngleRadians = 25 * Math.PI / 180,
        };
        var mesh = BrepTessellator.TessellateAll(record, options);
        var zeroTolerance = record with { Vertices = [.. record.Vertices.Select(v => v with { Tolerance = 0 })] };
        var exact = BrepTessellator.TessellateAll(zeroTolerance, options);
        await Assert.That(mesh.Vertices.SequenceEqual(exact.Vertices) && mesh.Triangles.SequenceEqual(exact.Triangles)).IsFalse();
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var sheet = native["sliver-sheet"];
        await Assert.That(observed.InvalidEdges).IsEqualTo((int)sheet[3]);
        await Assert.That(observed.Euler).IsEqualTo((int)sheet[4]);
        await Assert.That(observed.Area).IsEqualTo(sheet[5]).Within(1e-12);
        await Assert.That(observed.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(edge => edge.Length - 1));
        var relatedBody = native["sliver-body"];
        var relatedFace = native["sliver-body-face"];
        await Assert.That(relatedBody[2]).IsEqualTo(0);
        await Assert.That(relatedBody[3]).IsEqualTo(0);
        await Assert.That(relatedFace[0]).IsEqualTo(relatedFace[1]);
        await Assert.That(sheet[1]).IsGreaterThan(0);

        var normals = mesh.Triangles.Select(t => Normal(mesh.Vertices[t.A], mesh.Vertices[t.B], mesh.Vertices[t.C])).ToArray();
        var reference = normals[0];
        await Assert.That(normals.All(n => n.X * reference.X + n.Y * reference.Y + n.Z * reference.Z > 0)).IsTrue();
        foreach (var edge in mesh.EdgeVertices)
            for (var i = 1; i < edge.Length; i++)
                await Assert.That(mesh.Triangles.Count(t => Has(t, edge[i - 1]) && Has(t, edge[i]))).IsEqualTo(1);

        static bool Has(MeshTriangle t, int index) => t.A == index || t.B == index || t.C == index;
        static Coordinate3 Normal(Coordinate3 a, Coordinate3 b, Coordinate3 c) => new(
            (b.Y - a.Y) * (c.Z - a.Z) - (b.Z - a.Z) * (c.Y - a.Y),
            (b.Z - a.Z) * (c.X - a.X) - (b.X - a.X) * (c.Z - a.Z),
            (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X));
    }

    private static BrepRecord SliverFace(IReadOnlyDictionary<string, double[]> observations)
    {
        var vertices = observations["sliver-vertices"].Chunk(4)
            .Select(v => new VertexRecord(new(v[0], v[1], v[2]), null) { Tolerance = v[3] }).ToArray();
        var controls = observations["sliver-chart"].Take(12).Chunk(3).Select(p => new Coordinate3(p[0], p[1], p[2]));
        var surface = new SplineSurfaceRecord(1, 1, [.. controls], [0, 0, 1, 1], [0, 0, 1, 1], []);
        return new(BrepRecord.CurrentVersion, [.. vertices], [Edge(0, 1), Edge(1, 2), Edge(0, 2)],
            [new([new(0, null, false, Trim(new(0, 0), new(1, 0))), new(1, null, false, Trim(new(1, 0), new(1, 1))),
                new(null, 2, false, Trim(new(1, 1), new(0, 1))), new(2, null, true, Trim(new(0, 0), new(0, 1)))])],
            [new(surface, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);

        EdgeRecord Edge(int a, int b) => new(new SegmentRecord(vertices[a].Point, vertices[b].Point), 0, 1, a, b, false, null);
        static SplineCurve2dRecord Trim(Coordinate2 a, Coordinate2 b) => new(1, [a, b], [0, 0, 1, 1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("pole_reach", "TEDTOOLKIT_POLE_REACH_SOLIDCORE_REFERENCE");
}
