using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PlanarTessellationTests
{
    [Test]
    public async Task Should_keep_each_constraint_on_the_native_square_with_a_hole()
    {
        Coordinate2[] hole = [new(.4, .4), new(.4, .6), new(.6, .6), new(.6, .4)];
        var record = Sheet([new(0, 0), new(1, 0), new(1, 1), new(0, 1)], hole);
        var mesh = BrepTessellator.TessellateAll(record);
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.Area).IsEqualTo(.96).Within(1e-12);
        await Assert.That(geometry.Euler).IsEqualTo(0);
        await Assert.That(geometry.OpenEdges).IsEqualTo(8);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await CheckConstraints(mesh, Counts(record));
    }

    [Test]
    public async Task Should_mesh_a_concave_face_with_two_holes_and_keep_collinear_boundary_nodes()
    {
        var record = Sheet(
            [new(0, 0), new(4, 0), new(8, 0), new(12, 0), new(12, 10), new(8, 10), new(8, 4),
                new(4, 4), new(4, 10), new(0, 10)],
            [new(1, 2), new(1, 7), new(3, 5)],
            [new(9, 5), new(10, 8), new(11, 5)]);
        var mesh = BrepTessellator.TessellateAll(record);
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.Area).IsEqualTo(88).Within(1e-12);
        await Assert.That(geometry.Euler).IsEqualTo(-1);
        await Assert.That(geometry.OpenEdges).IsEqualTo(16);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(18);
        await CheckConstraints(mesh, Counts(record));
        await CheckDelaunay(mesh);
    }

    [Test]
    public async Task Should_keep_both_uses_of_an_internal_slit_without_cutting_the_region()
    {
        Coordinate2[] boundary =
        [
            .. Enumerable.Range(1, 4).Select(v => new Coordinate2(3, v)),
            .. Enumerable.Range(0, 3).Reverse().Select(u => new Coordinate2(u, 4)),
            .. Enumerable.Range(0, 4).Reverse().Select(v => new Coordinate2(0, v)),
            .. Enumerable.Range(1, 8).Select(u => new Coordinate2(u, 0)),
            .. Enumerable.Range(1, 4).Select(v => new Coordinate2(8, v)),
            .. Enumerable.Range(3, 5).Reverse().Select(u => new Coordinate2(u, 4)),
            .. Enumerable.Range(2, 2).Reverse().Select(v => new Coordinate2(3, v)),
        ];
        var record = Sheet(boundary);
        var mesh = BrepTessellator.TessellateAll(record);
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.Area).IsEqualTo(32d).Within(1e-12);
        await Assert.That(geometry.Euler).IsEqualTo(1);
        await Assert.That(geometry.OpenEdges).IsEqualTo(24);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await CheckConstraints(mesh, Counts(record));
    }

    [Test]
    public async Task Should_weld_the_coincident_copies_of_a_shared_hole_corner()
    {
        var shared = new Coordinate2(2, 2);
        var record = Sheet(
            [new(0, 0), new(4, 0), new(4, 4), new(0, 4)],
            [new(1, 1), new(1, 3), shared],
            [shared, new(3, 3), new(3, 1)]);
        var vertex = record.Vertices.IndexOf(new(new(shared.X, shared.Y, 0), null));
        var duplicate = record.Vertices.Length;
        var altered = record.Edges;
        foreach (var trim in record.Loops[2].Trims)
        {
            var index = trim.Edge!.Value;
            var edge = altered[index];
            altered = altered.SetItem(index, edge with
            {
                StartVertex = edge.StartVertex == vertex ? duplicate : edge.StartVertex,
                EndVertex = edge.EndVertex == vertex ? duplicate : edge.EndVertex,
            });
        }
        record = record with { Vertices = record.Vertices.Add(record.Vertices[vertex]), Edges = altered };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var mesh = BrepTessellator.TessellateAll(record);
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.Area).IsEqualTo(14d).Within(1e-12);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(geometry.OpenEdges).IsEqualTo(10);
        await Assert.That(mesh.TopologicalVertices[vertex]).IsEqualTo(mesh.TopologicalVertices[duplicate]);
        await Assert.That(mesh.Vertices.Length).IsEqualTo(duplicate);
        await CheckConstraints(mesh, Counts(record));
    }

    [Test]
    public async Task Should_reject_crossed_planar_constraints()
    {
        var record = Sheet([new(0, 0), new(1, 1), new(1, 0), new(0, 1)]);
        Action tessellate = () => BrepTessellator.TessellateAll(record);
        await Assert.That(tessellate).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_recover_constraints_on_varied_concave_loops()
    {
        var random = new Random(20261122);
        Coordinate2[] hole = [new(-.15, -.1), new(-.15, .1), new(.15, .1), new(.15, -.1)];
        for (var sample = 0; sample < 32; sample++)
        {
            var outer = new Coordinate2[10 + sample];
            var twiceArea = 0d;
            for (var i = 0; i < outer.Length; i++)
            {
                var angle = Math.Tau * i / outer.Length;
                var radius = .5 + random.NextDouble() * 2;
                outer[i] = new(radius * Math.Cos(angle), radius * Math.Sin(angle));
            }
            for (var i = 0; i < outer.Length; i++)
            {
                var a = outer[i];
                var b = outer[(i + 1) % outer.Length];
                twiceArea += a.X * b.Y - a.Y * b.X;
            }
            var mesh = BrepTessellator.TessellateAll(Sheet(outer, hole));
            var geometry = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(geometry.Area).IsEqualTo(twiceArea / 2 - .06).Within(1e-10).Because($"outline {sample}");
            await Assert.That(geometry.InvalidEdges).IsEqualTo(0).Because($"outline {sample}");
            await Assert.That(geometry.OpenEdges).IsEqualTo(mesh.EdgeVertices.Length).Because($"outline {sample}");
            await CheckDelaunay(mesh);
        }
    }

    private static BrepRecord Sheet(Coordinate2[] outer, params Coordinate2[][] holes)
    {
        Coordinate2[][] rings = [outer, .. holes];
        var points = rings.SelectMany(ring => ring).Distinct().ToArray();
        var indices = points.Select((point, index) => (point, index)).ToDictionary(pair => pair.point, pair => pair.index);
        var vertices = points.Select(point => new VertexRecord(new(point.X, point.Y, 0), null)).ToArray();
        var edges = new List<EdgeRecord>();
        var loops = new List<LoopRecord>();
        var sides = new Dictionary<(int, int), int>();
        foreach (var ring in rings)
        {
            var trims = new TrimRecord[ring.Length];
            for (var i = 0; i < ring.Length; i++)
            {
                var a = indices[ring[i]];
                var b = indices[ring[(i + 1) % ring.Length]];
                var (first, last) = Ordered(a, b);
                if (!sides.TryGetValue((first, last), out var index))
                {
                    index = edges.Count;
                    sides.Add((first, last), index);
                    edges.Add(new(new SegmentRecord(vertices[first].Point, vertices[last].Point), 0, 1, first, last, false, null));
                }
                trims[i] = new(index, null, a != first, new SplineCurve2dRecord(1, [points[first], points[last]], [0, 0, 1, 1]));
            }
            loops.Add(new([.. trims]));
        }
        var bounds = new FaceDomainRecord(points.Min(p => p.X), points.Min(p => p.Y), points.Max(p => p.X), points.Max(p => p.Y));
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var face = FaceRecord.FromPlane(plane, bounds, [.. Enumerable.Range(0, loops.Count)]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops], [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static int[] Counts(BrepRecord record) =>
        record.Loops.SelectMany(loop => loop.Trims).GroupBy(trim => trim.Edge!.Value).OrderBy(group => group.Key)
            .Select(group => group.Count()).ToArray();

    private static async Task CheckConstraints(BrepMesh mesh, int[] counts)
    {
        var sides = MeshSides(mesh);
        for (var i = 0; i < mesh.EdgeVertices.Length; i++)
        {
            var samples = mesh.EdgeVertices[i];
            for (var j = 1; j < samples.Length; j++)
            {
                var edge = Ordered(samples[j - 1], samples[j]);
                await Assert.That(sides[edge].Count).IsEqualTo(counts[i]).Because($"constraint {i}:{j - 1}");
            }
        }
    }

    internal static async Task CheckDelaunay(BrepMesh mesh)
    {
        var constrained = mesh.EdgeVertices.SelectMany(samples => samples.Zip(samples.Skip(1), Ordered)).ToHashSet();
        foreach (var (side, opposite) in MeshSides(mesh))
        {
            if (opposite.Count != 2 || constrained.Contains(side))
                continue;
            var a = mesh.Vertices[side.Item1];
            var b = mesh.Vertices[side.Item2];
            var c = mesh.Vertices[opposite[0]];
            var d = mesh.Vertices[opposite[1]];
            if (Cross(c, d, a) * Cross(c, d, b) >= 0)
                continue;
            if (Cross(a, b, c) < 0)
                (a, b) = (b, a);
            var determinant = NormSquared(a, d) * Cross(d, b, c) +
                NormSquared(b, d) * Cross(d, c, a) + NormSquared(c, d) * Cross(d, a, b);
            await Assert.That(determinant).IsLessThanOrEqualTo(1e-8).Because($"unconstrained side {side}");
        }
    }

    private static double NormSquared(Coordinate3 a, Coordinate3 origin) =>
        (a.X - origin.X) * (a.X - origin.X) + (a.Y - origin.Y) * (a.Y - origin.Y);

    private static double Cross(Coordinate3 a, Coordinate3 b, Coordinate3 c) =>
        (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);

    private static Dictionary<(int, int), List<int>> MeshSides(BrepMesh mesh)
    {
        var sides = new Dictionary<(int, int), List<int>>();
        foreach (var t in mesh.Triangles)
        {
            Add(t.A, t.B, t.C);
            Add(t.B, t.C, t.A);
            Add(t.C, t.A, t.B);
        }
        return sides;

        void Add(int a, int b, int opposite)
        {
            var side = Ordered(a, b);
            if (!sides.TryGetValue(side, out var uses))
                sides.Add(side, uses = []);
            uses.Add(opposite);
        }
    }

    private static (int, int) Ordered(int a, int b) => a < b ? (a, b) : (b, a);
}
