using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class TrimmedFaceGridTests
{
    [Test]
    [Arguments("disc")]
    [Arguments("hole")]
    [Arguments("hole-traces")]
    [Arguments("hanging-nodes")]
    [Arguments("open-trace")]
    [Arguments("snapped-traces")]
    [Arguments("concave")]
    [Arguments("empty")]
    public async Task Should_match_the_pinned_grid_and_fill_the_band_without_changing_boundary_edges(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("trimmed_face_grid", "TEDTOOLKIT_TRIMMED_FACE_GRID_REFERENCE");
        var row = observations[name];
        var index = 0;
        var scale = new Vector2d(row[index++], row[index++]);
        var boundary = new List<Point2d>();
        var count = ReadCount();
        for (var i = 0; i < count; i++)
            boundary.Add(new(row[index++], row[index++]));
        var loops = new int[ReadCount()][];
        for (var i = 0; i < loops.Length; i++)
            loops[i] = Enumerable.Range(ReadCount(), ReadCount()).ToArray();
        var u = ReadLines();
        var v = ReadLines();
        var traces = new TrimmedFaceGrid.Trace[ReadCount()];
        for (var i = 0; i < traces.Length; i++)
            traces[i] = new(ReadCount() == 0 ? SurfaceParameterAxis.U : SurfaceParameterAxis.V,
                row[index++], row[index++], row[index++]);
        var expected = ReadCount();

        var result = TrimmedFaceGrid.TryCreate(boundary, loops, u, v, scale, traces);

        await Assert.That(result?.Interior.Length ?? -1).IsEqualTo(expected);
        if (result is null)
            return;
        foreach (var p in result.Interior)
        {
            await Assert.That(p.X).IsEqualTo(row[index++]).Within(2e-14);
            await Assert.That(p.Y).IsEqualTo(row[index++]).Within(2e-14);
        }
        await Assert.That(result.Triangles.Length).IsEqualTo(ReadCount());
        var uses = new Dictionary<(int A, int B), int>();
        Point2d[] points = [.. boundary, .. result.Interior];
        var area = 0d;
        foreach (var (a, b, c) in result.Triangles)
        {
            var twiceArea = points[b].OffsetFrom(points[a]).Cross(points[c].OffsetFrom(points[a]));
            await Assert.That(twiceArea).IsGreaterThan(0);
            area += .5 * twiceArea;
            CountEdge(a, b);
            CountEdge(b, c);
            CountEdge(c, a);
        }

        var boundaryArea = 0d;
        foreach (var loop in loops)
            for (var i = 0; i < loop.Length; i++)
            {
                var a = loop[i];
                var b = loop[(i + 1) % loop.Length];
                var (p, q) = (points[a], points[b]);
                boundaryArea += .5 * (p.X * q.Y - p.Y * q.X);
                await Assert.That(uses.GetValueOrDefault((a, b))).IsEqualTo(1);
                uses.Remove((a, b));
            }
        await Assert.That(area).IsEqualTo(boundaryArea).Within(1e-11);
        foreach (var (edge, used) in uses)
        {
            await Assert.That(used).IsEqualTo(1);
            await Assert.That(uses.GetValueOrDefault((edge.B, edge.A))).IsEqualTo(1);
        }

        int ReadCount() => (int)row[index++];
        double[] ReadLines()
        {
            var length = ReadCount();
            var values = row[index..(index + length)];
            index += length;
            return values;
        }
        void CountEdge(int a, int b) => uses[(a, b)] = uses.GetValueOrDefault((a, b)) + 1;
    }

    [Test]
    [Arguments(-1, .5, 2, .5, true)]
    [Arguments(-1, 2, 2, 2, false)]
    [Arguments(.5, .5, .6, .6, true)]
    [Arguments(2, 0, 3, 1, false)]
    [Arguments(1, 1, 2, 2, true)]
    public async Task Should_clip_against_a_closed_box(double ax, double ay, double bx, double by, bool expected)
    {
        await Assert.That(TrimmedFaceGrid.Meets(new(ax, ay), new(bx, by), new(0, 0), new(1, 1))).IsEqualTo(expected);
    }

    [Test]
    [Arguments(200_000, true)]
    [Arguments(0, false)]
    public async Task Should_keep_a_record_face_hole_and_the_same_shared_edge_samples(int budget, bool expectInterior)
    {
        var record = SurfaceChartRefinementTests.LatticeSheet();
        var options = new BrepTessellationOptions(.02, maximumEdgeLength: 1)
        {
            UseStructuredFaceGrids = true,
            MaximumInteriorPointsPerFace = budget,
            IncludeCornerNormals = true,
        };
        var result = BrepTessellator.TessellateAll(record, options);
        var boundary = result.EdgeVertices.SelectMany(edge => edge).ToHashSet();
        var observed = HollowCylinderTests.MeasureMesh(result);

        await Assert.That(result.Vertices.Length > boundary.Count).IsEqualTo(expectInterior);
        await Assert.That(observed.Area).IsEqualTo(96).Within(1e-10);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.OpenEdges).IsEqualTo(result.EdgeVertices.Sum(edge => edge.Length - 1));
        await Assert.That(observed.Euler).IsEqualTo(0);
        await Assert.That(result.CornerNormals.Length).IsEqualTo(result.Triangles.Length);
        foreach (var t in result.Triangles)
        {
            var (a, b, c) = (result.Vertices[t.A], result.Vertices[t.B], result.Vertices[t.C]);
            var x = (a.X + b.X + c.X) / 3;
            var y = (a.Y + b.Y + c.Y) / 3;
            await Assert.That(x is > 4 and < 6 && y is > 4 and < 6).IsFalse();
        }

        var baseline = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02, maximumEdgeLength: 1));
        for (var i = 0; i < result.EdgeVertices.Length; i++)
        {
            var actual = result.EdgeVertices[i].Select(index => result.Vertices[index]);
            var expected = baseline.EdgeVertices[i].Select(index => baseline.Vertices[index]);
            await Assert.That(actual.SequenceEqual(expected)).IsTrue();
        }
    }
}
