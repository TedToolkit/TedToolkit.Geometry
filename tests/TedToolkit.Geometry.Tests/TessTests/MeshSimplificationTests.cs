using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class MeshSimplificationTests
{
    [Test]
    public async Task Should_match_native_levels_and_keep_the_open_outline()
    {
        var native = (await CurvatureSampleReference.Read())["mesh-simplify-sheet"];
        var (positions, triangles) = MakeSoup(8, sphere: false);
        var levels = MeshSimplification.CreateLevels(positions, triangles, [128, 64, 24, 8]);
        await Assert.That(levels.Length).IsEqualTo((int)native[0]);
        foreach (var (level, index) in levels.Select((level, index) => (level, index)))
        {
            var expected = native.AsSpan(1 + index * 13, 13).ToArray();
            var (area, volume, bounds, boundary, invalid) = Measure(level);
            await Assert.That(level.Vertices.Length).IsEqualTo((int)expected[0]);
            await Assert.That(level.Triangles.Length).IsEqualTo((int)expected[1]);
            await Assert.That(level.SampledDeviation).IsEqualTo(expected[2]).Within(1e-12);
            await Assert.That(area).IsEqualTo(expected[3]).Within(1e-12);
            await Assert.That(area).IsEqualTo(32d).Within(1e-12);
            await Assert.That(volume).IsEqualTo(expected[4]);
            await Assert.That(bounds).IsEqualTo(new Bounds3d(0, 0, 0, 8, 4, 0));
            await Assert.That(boundary).IsEqualTo((int)expected[11]);
            await Assert.That(invalid).IsEqualTo(0);
            await Assert.That(level.Triangles.All(t => t.Face >= 0 && t.Face < triangles.Length)).IsTrue();
            await Assert.That(level.Triangles.Select(t => t.Face).Distinct().Count()).IsEqualTo(level.Triangles.Length);
        }
        var again = MeshSimplification.CreateLevels(positions, triangles, [64, 24, 8]);
        await Assert.That(levels.Zip(again).All(pair => pair.First.Vertices.SequenceEqual(pair.Second.Vertices) &&
            pair.First.Triangles.SequenceEqual(pair.Second.Triangles))).IsTrue();
    }

    [Test]
    public async Task Should_reduce_the_native_closed_sphere_and_measure_the_directed_error()
    {
        var native = (await CurvatureSampleReference.Read())["mesh-simplify-sphere"];
        var (positions, triangles) = MakeSoup(24, sphere: true);
        var levels = MeshSimplification.CreateLevels(positions, triangles, [552, 240, 120]);
        await Assert.That(levels.Length).IsEqualTo((int)native[0]);
        var originalFacets = triangles.Select(t => new Triangle3d(positions[t.A], positions[t.B], positions[t.C])).ToArray();
        var originalSamples = positions.Distinct().Concat(triangles.Select(t => Centroid(positions[t.A], positions[t.B], positions[t.C]))).ToArray();
        var lastError = 0d;
        var lastForward = 0d;
        for (var i = 0; i < levels.Length; i++)
        {
            var level = levels[i];
            var expected = native.AsSpan(1 + i * 13, 13).ToArray();
            var (area, volume, _, boundary, invalid) = Measure(level);
            await Assert.That(level.Vertices.Length).IsEqualTo((int)expected[0]);
            await Assert.That(level.Triangles.Length).IsEqualTo((int)expected[1]);
            var retainedFacets = level.Triangles.Select(t => new Triangle3d(level.Vertices[t.A], level.Vertices[t.B], level.Vertices[t.C])).ToArray();
            var samples = level.Vertices.Concat(level.Triangles.Select(t => Centroid(level.Vertices[t.A], level.Vertices[t.B], level.Vertices[t.C])));
            var forward = samples.Max(point => originalFacets.Min(t => t.ClosestPointTo(point).Distance));
            var reverse = originalSamples.Max(point => retainedFacets.Min(t => t.ClosestPointTo(point).Distance));
            // The historical fixture records the directed error before the native reverse measurement was added.
            lastForward = Math.Max(lastForward, forward);
            await Assert.That(lastForward).IsEqualTo(expected[2]).Within(.45);
            await Assert.That(level.SampledDeviation).IsEqualTo(Math.Max(lastError, Math.Max(forward, reverse))).Within(1e-10);
            await Assert.That(area).IsEqualTo(expected[3]).Within(400);
            await Assert.That(volume).IsEqualTo(expected[4]).Within(7000);
            await Assert.That(level.SampledDeviation).IsGreaterThanOrEqualTo(lastError);
            await Assert.That(boundary).IsEqualTo(0);
            await Assert.That(invalid).IsEqualTo(0);
            await Assert.That(volume).IsEqualTo(4d / 3 * Math.PI * 125000).Within(26000);
            lastError = level.SampledDeviation;
        }

    }

    /// <summary>Verifies that a reverse deviation sample can project onto the interior of a short retained edge.</summary>
    [Test]
    [Arguments(0, false)]
    [Arguments(-44, false)]
    [Arguments(-44, true)]
    public async Task Should_measure_deviation_to_the_interior_of_a_short_source_edge(int scaleExponent, bool translate)
    {
        var scale = Math.ScaleB(1, scaleExponent);
        var origin = translate ? new Point3d(4 * scale, -3 * scale, 2 * scale) : default;
        Point3d[] positions = [At(0, 0, 0), At(1, 0, 0), At(0, 1, 0), At(.5, 0, .5)];
        MeshTriangle[] triangles = [new(0, 1, 2, 17), new(1, 0, 3, 91)];

        var level = MeshSimplification.CreateLevels(positions, triangles, [1]).Single();

        await Assert.That(level.Triangles.Single()).IsEqualTo(new MeshTriangle(0, 1, 2, 17));
        await Assert.That(level.Vertices.Length).IsEqualTo(3);
        await Assert.That(level.Vertices[0]).IsEqualTo(positions[0]);
        await Assert.That(level.Vertices[2]).IsEqualTo(positions[2]);
        var moved = level.Vertices[1].OffsetFrom(origin);
        await Assert.That(moved.X / scale).IsEqualTo(62d / 111).Within(1e-12);
        await Assert.That(moved.Y / scale).IsEqualTo(35d / 111).Within(1e-12);
        await Assert.That(moved.Z / scale).IsEqualTo(50d / 111).Within(1e-12);

        // The farthest reverse sample is the original vertex (1,0,0). Its perpendicular foot lies
        // inside the retained edge from the origin to (62,35,50)/111, whose squared length is 87²/111².
        await Assert.That(level.SampledDeviation / scale).IsEqualTo(Math.Sqrt(35 * 35 + 50 * 50) / 87).Within(1e-12);

        Point3d At(double x, double y, double z) => new(origin.X + scale * x, origin.Y + scale * y, origin.Z + scale * z);
    }

    [Test]
    [Arguments(MeshVertexWeldOrder.VertexOrder, "vertex-order")]
    [Arguments(MeshVertexWeldOrder.TriangleOrder, "triangle-order")]
    public async Task Should_match_native_weld_order_and_ignore_invalid_facets(MeshVertexWeldOrder order, string name)
    {
        var reference = await CurvatureSampleReference.Read();
        var native = reference[$"mesh-simplify-{name}"];
        Point3d[] positions = [new(-10, 0, 0), new(1, 0, 0), default, new(1, 1, 0), new(-0d, 0, 0), new(0, 1, 0), new(double.NaN, 0, 0)];
        MeshTriangle[] triangles = [new(2, 1, int.MaxValue, 0), new(4, 1, 5, 1), new(2, 4, 3, 2), new(1, 3, 5, 3), new(2, 6, 5, 4)];
        var levels = MeshSimplification.CreateLevels(positions, triangles, [1], order);
        await Assert.That(levels.Length).IsEqualTo((int)native[0]);
        var result = levels.Single();
        await Assert.That(result.Vertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Triangles.Length).IsEqualTo((int)native[2]);
        // The original bottom corner projects to the interior of a sloping retained edge;
        // the historical native row stores only the previous forward error.
        await Assert.That(result.SampledDeviation).IsEqualTo(Math.Sqrt(.2)).Within(1e-12);
        for (var i = 0; i < result.Vertices.Length; i++)
        {
            var start = 4 + i * 4;
            var point = result.Vertices[i];
            await Assert.That(point).IsEqualTo(new Point3d(native[start], native[start + 1], native[start + 2]));
            await Assert.That(double.IsNegative(point.X)).IsEqualTo(native[start + 3] != 0);
        }
        var startTriangle = 4 + 4 * result.Vertices.Length;
        var t = result.Triangles.Single();
        await Assert.That((t.A, t.B, t.C)).IsEqualTo(((int)native[startTriangle], (int)native[startTriangle + 1], (int)native[startTriangle + 2]));
        await Assert.That(t.Face == 1 || t.Face == 3).IsTrue();
        var empty = MeshSimplification.CreateLevels(positions, [triangles[0], triangles[2], triangles[4]], [0], order);
        await Assert.That(empty.Length).IsEqualTo((int)reference["mesh-simplify-empty"][0]);
    }

    [Test]
    public async Task Should_measure_the_part_left_out_by_a_thin_plate_level()
    {
        // cad-geom/src/simplify/tests.rs::a_level_that_leaves_out_part_of_a_thin_plate_reports_the_part_left_out.
        int[][] quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        var positions = new List<Point3d>();
        var triangles = new List<MeshTriangle>();
        foreach (var quad in quads)
        {
            var start = positions.Count;
            positions.AddRange(quad.Select(i => new Point3d((i & 1) != 0 ? 1200 : 0,
                (i & 2) != 0 ? 3 : 0, (i & 4) != 0 ? 2400 : 0)));
            triangles.Add(new(start, start + 1, start + 2, triangles.Count));
            triangles.Add(new(start, start + 2, start + 3, triangles.Count));
        }
        var levels = MeshSimplification.CreateLevels(positions.ToArray(), triangles.ToArray(), [triangles.Count / 4]);
        await Assert.That(levels.IsEmpty).IsFalse();
        var samples = positions.Concat(triangles.Select(t => Centroid(positions[t.A], positions[t.B], positions[t.C])));
        foreach (var level in levels)
        {
            var retained = level.Triangles.Select(t => new Triangle3d(level.Vertices[t.A], level.Vertices[t.B], level.Vertices[t.C])).ToArray();
            var worst = samples.Max(point => retained.Min(t => t.ClosestPointTo(point).Distance));
            await Assert.That(worst).IsLessThanOrEqualTo(level.SampledDeviation + 1e-9);
        }
    }

    [Test]
    public async Task Should_not_emit_a_level_whose_last_triangle_was_collapsed()
    {
        var levels = MeshSimplification.CreateLevels([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)],
            [new(0, 1, 2, 0)], [0]);
        await Assert.That(levels.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_skip_insignificant_levels_and_honor_cancellation()
    {
        var (positions, triangles) = MakeSoup(8, sphere: false);
        var ineffective = MeshSimplification.CreateLevels(positions, triangles, [120, 20]);
        await Assert.That(ineffective.IsEmpty).IsTrue();
        await Assert.That(() => MeshSimplification.CreateLevels(positions, triangles, [-1])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => MeshSimplification.CreateLevels(positions, triangles, [1], cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static (double Area, double Volume, Bounds3d Bounds, int Boundary, int Invalid) Measure(TriangleMeshLevel level)
    {
        var bounds = Bounds3d.Empty;
        foreach (var point in level.Vertices)
            bounds = bounds.Include(point);
        var edges = new Dictionary<(int, int), (int Count, int Balance)>();
        var area = 0d;
        var volume = 0d;
        foreach (var t in level.Triangles)
        {
            var a = level.Vertices[t.A];
            var b = level.Vertices[t.B];
            var c = level.Vertices[t.C];
            area += Math.Sqrt(new Triangle3d(a, b, c).AreaSquared);
            volume += a.OffsetFrom(default).Dot(b.OffsetFrom(default).Cross(c.OffsetFrom(default))) / 6;
            Count(t.A, t.B);
            Count(t.B, t.C);
            Count(t.C, t.A);
        }
        return (area, volume, bounds, edges.Values.Count(edge => edge.Count == 1),
            edges.Values.Count(edge => edge.Count > 2 || edge.Count == 2 && edge.Balance != 0));

        void Count(int a, int b)
        {
            var key = (Math.Min(a, b), Math.Max(a, b));
            var edge = edges.GetValueOrDefault(key);
            edges[key] = (edge.Count + 1, edge.Balance + (a < b ? 1 : -1));
        }
    }

    private static Point3d Centroid(Point3d a, Point3d b, Point3d c) =>
        new((a.X + b.X + c.X) * (1d / 3), (a.Y + b.Y + c.Y) * (1d / 3), (a.Z + b.Z + c.Z) * (1d / 3));

    private static (Point3d[] Vertices, MeshTriangle[] Triangles) MakeSoup(int n, bool sphere)
    {
        var vertices = new List<Point3d>();
        var triangles = new List<MeshTriangle>();
        for (var i = 0; i < n; i++)
        for (var j = 0; j < (sphere ? 2 * n : n); j++)
        {
            var a = At(i, j);
            var b = At(i + 1, j);
            var c = At(i + 1, j + 1);
            var d = At(i, j + 1);
            if (sphere)
            {
                if (i > 0)
                    Append(a, c, d);
                if (i + 1 < n)
                    Append(a, b, c);
            }
            else
            {
                Append(a, b, c);
                Append(a, c, d);
            }
        }
        return (vertices.ToArray(), triangles.ToArray());

        Point3d At(int i, int j)
        {
            if (!sphere)
                return new(i, .5 * j, 0);
            var t = Math.PI * i / n;
            var p = Math.Tau * (j % (2 * n)) / (2 * n);
            var radial = i == 0 || i == n ? 0 : Math.Sin(t);
            return new(50 * radial * Math.Cos(p), 50 * radial * Math.Sin(p), 50 * Math.Cos(t));
        }

        void Append(Point3d a, Point3d b, Point3d c)
        {
            var k = vertices.Count;
            vertices.Add(a);
            vertices.Add(b);
            vertices.Add(c);
            triangles.Add(new(k, k + 1, k + 2, triangles.Count));
        }
    }
}
