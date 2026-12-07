using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class RetracedBoundaryCoverageTests
{
    /// <summary>Keeps one triangle on each side of the pinned rectangular face's internal slit.</summary>
    [Test]
    public async Task Should_keep_both_directions_of_the_native_internal_slit()
    {
        var record = Sheet(outside: false);
        var mesh = BrepTessellator.TessellateAll(record);
        var incidence = record.Loops[0].Trims.GroupBy(trim => trim.Edge!.Value);
        var slitEdges = incidence.Where(group => group.Count() == 2).Select(group => group.Key).ToArray();
        await Assert.That(slitEdges.Length).IsEqualTo(3);
        await Assert.That(HollowCylinderTests.MeasureMesh(mesh).Area).IsEqualTo(32d).Within(1e-12);
        foreach (var index in slitEdges)
        {
            var edge = mesh.EdgeVertices[index];
            await Assert.That(edge.Length).IsEqualTo(2);
            await Assert.That(mesh.Triangles.Count(t => HasSide(t.A, t.B, t.C, edge[0], edge[1]))).IsEqualTo(1);
            await Assert.That(mesh.Triangles.Count(t => HasSide(t.A, t.B, t.C, edge[1], edge[0]))).IsEqualTo(1);
        }
    }

    /// <summary>Refuses a sampled retrace that has no face triangles on either side.</summary>
    [Test]
    public async Task Should_refuse_a_slit_reflected_outside_the_face()
    {
        var record = Sheet(outside: true);
        await Assert.That(() => BrepTessellator.TessellateAll(record)).Throws<NotSupportedException>()
            .WithMessageMatching("*face 0*boundary constraints*");
    }

    /// <summary>Reports the refused source face and keeps the independent sheet and all sampled edge slots.</summary>
    [Test]
    public async Task Should_keep_the_other_sheet_after_refusing_an_exterior_retrace()
    {
        var options = new BrepTessellationOptions(.01) { IncludeCornerNormals = true };
        var valid = BrepTessellator.TessellateAvailable(Sheet(outside: false, survivor: true), options);
        var mesh = BrepTessellator.TessellateAvailable(Sheet(outside: true, survivor: true), options);

        await Assert.That(valid.UnmeshedFaces.IsEmpty).IsTrue();
        var refusal = mesh.UnmeshedFaces.Single();
        await Assert.That(refusal.Face).IsEqualTo(0);
        await Assert.That(refusal.Edge).IsNull();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.EdgeVertices.Zip(valid.EdgeVertices, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(valid.EdgeVertices.Length);
        await Assert.That(mesh.Triangles.SequenceEqual(valid.Triangles.Where(t => t.Face == 1))).IsTrue();
        await Assert.That(mesh.Triangles.All(t => t.Face == 1)).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        await Assert.That(HollowCylinderTests.MeasureMesh(mesh).Area).IsEqualTo(4d).Within(1e-12);
    }

    /// <summary>Checks that the structured band retains both sides of an internal slit and refuses an exterior one.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_apply_authored_slit_coverage_to_the_structured_grid(bool outside)
    {
        var ring = Boundary(outside);
        var unique = ring.Distinct().ToArray();
        var slots = unique.Select((p, i) => (p, i)).ToDictionary(pair => pair.p, pair => pair.i);
        var chart = unique.Select(p => new Point2d(p.X, p.Y)).ToList();
        int[][] loops = [Array.ConvertAll(ring, p => slots[p])];
        var u = Enumerable.Range(0, 17).Select(i => i * .5).ToArray();
        var v = Enumerable.Range(0, outside ? 15 : 9).Select(i => i * .5).ToArray();

        var grid = TrimmedFaceGrid.TryCreate(chart, loops, u, v, new(1, 1));
        if (outside)
        {
            await Assert.That(grid).IsNull();
            return;
        }

        await Assert.That(grid).IsNotNull();
        if (grid is null)
            return;
        await Assert.That(grid.Interior.Length).IsGreaterThan(0);
        for (var j = 0; j < 3; j++)
        {
            var a = loops[0][j];
            var b = loops[0][j + 1];
            await Assert.That(grid.Triangles.Count(t => HasSide(t.A, t.B, t.C, a, b))).IsEqualTo(1);
            await Assert.That(grid.Triangles.Count(t => HasSide(t.A, t.B, t.C, b, a))).IsEqualTo(1);
        }
    }

    /// <summary>Leaves a generated two-way side outside the retained band free of authored coverage requirements.</summary>
    [Test]
    public async Task Should_keep_generated_stairs_out_of_the_authored_retrace_check()
    {
        Point2d[] chart =
        [
            new(0, 0), new(8, 0), new(8, 4), new(0, 4),
            new(2, 1), new(6, 1), new(6, 3), new(2, 3),
            new(3, 2), new(5, 2),
        ];
        int[][] loops = [[0, 1, 2, 3]];
        // The rectangular patch belongs to the grid rather than the band. Both uses of the
        // extra generated side inside it are absent from the returned band triangles.
        List<(int A, int B)> stairs = [(4, 5), (5, 6), (6, 7), (7, 4), (8, 9), (9, 8)];
        var band = PlanarTriangulation.TriangulateBand(chart, loops, stairs, new(1, 1));
        await Assert.That(band).IsNotNull();
        if (band is null)
            return;
        var area = band.Sum(t => .5 * chart[t.B].OffsetFrom(chart[t.A]).Cross(chart[t.C].OffsetFrom(chart[t.A])));
        await Assert.That(area).IsEqualTo(24d).Within(1e-12);
        await Assert.That(band.All(t => t.A < 8 && t.B < 8 && t.C < 8)).IsTrue();
    }

    private static bool HasSide(int a, int b, int c, int from, int to) =>
        a == from && b == to || b == from && c == to || c == from && a == to;

    private static Coordinate2[] Boundary(bool outside)
    {
        // The pinned solidcore-tess mesher/tests.rs slit, reflected across y=4 for the refusal.
        return
        [
            .. Enumerable.Range(1, 4).Select(Slit),
            .. Enumerable.Range(0, 3).Reverse().Select(u => new Coordinate2(u, 4)),
            .. Enumerable.Range(0, 4).Reverse().Select(v => new Coordinate2(0, v)),
            .. Enumerable.Range(1, 8).Select(u => new Coordinate2(u, 0)),
            .. Enumerable.Range(1, 4).Select(v => new Coordinate2(8, v)),
            .. Enumerable.Range(3, 5).Reverse().Select(u => new Coordinate2(u, 4)),
            .. Enumerable.Range(2, 2).Reverse().Select(Slit),
        ];

        Coordinate2 Slit(int y) => new(3, outside ? 8 - y : y);
    }

    private static BrepRecord Sheet(bool outside, bool survivor = false)
    {
        var primary = Boundary(outside);
        Coordinate2[][] rings = survivor ? [primary, [new(20, 0), new(22, 0), new(22, 2), new(20, 2)]] : [primary];
        var points = rings.SelectMany(ring => ring).Distinct().ToArray();
        var slots = points.Select((p, i) => (p, i)).ToDictionary(pair => pair.p, pair => pair.i);
        var vertices = Array.ConvertAll(points, p => new VertexRecord(new(p.X, p.Y, 0), null));
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var edges = new List<EdgeRecord>();
        var loops = new List<LoopRecord>();
        var faces = new List<FaceRecord>();
        var sides = new Dictionary<(int, int), int>();
        foreach (var ring in rings)
        {
            var trims = new TrimRecord[ring.Length];
            for (var i = 0; i < ring.Length; i++)
            {
                var a = slots[ring[i]];
                var b = slots[ring[(i + 1) % ring.Length]];
                var (first, last) = a < b ? (a, b) : (b, a);
                if (!sides.TryGetValue((first, last), out var index))
                {
                    index = edges.Count;
                    sides.Add((first, last), index);
                    edges.Add(new(new SegmentRecord(vertices[first].Point, vertices[last].Point), 0, 1, first, last, false, null));
                }
                trims[i] = new(index, null, a != first, new SplineCurve2dRecord(1, [points[first], points[last]], [0, 0, 1, 1]));
            }
            var bounds = new FaceDomainRecord(ring.Min(p => p.X), ring.Min(p => p.Y), ring.Max(p => p.X), ring.Max(p => p.Y));
            faces.Add(FaceRecord.FromPlane(plane, bounds, [loops.Count]));
            loops.Add(new([.. trims]));
        }
        var shells = Enumerable.Range(0, faces.Count).Select(i => new ShellRecord([new(i, false)], [])).ToArray();
        var region = new RegionRecord(true, false, [.. Enumerable.Range(0, shells.Length).Select(i => new ShellUseRecord(i, false))]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops], [.. faces], [.. shells], [region]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
