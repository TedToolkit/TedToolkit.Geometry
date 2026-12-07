namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class StitchAndOrientWithReportTests
{
    /// <summary>Refuses a crossing match between two pairs of lamina faces on the same edge.</summary>
    [Test]
    [Arguments(0, 0, 2, 1, 3)]
    [Arguments(1, 1, 3, 2, 0)]
    [Arguments(2, 0, 2, 3, 1)]
    public async Task Should_sew_neighboring_lamina_faces_around_the_shared_edge(int referenceOrder, int first, int second, int third, int fourth)
    {
        var reference = await ReadReference();
        var key = $"radial-{referenceOrder}";
        int[] order = [first, second, third, fourth];
        var sheets = order.Select(CreateRadialSheet).ToArray();
        var outcome = BrepStitcher.StitchAndOrientWithReport(sheets);

        await CheckTopology(outcome.Body, reference[key + "-topology"]);
        var rows = reference[key].Chunk(5).ToArray();
        await Compare(outcome.Closures.Where(closure => closure.Change is BrepStitchChange.VertexMerge), rows, 0, 0);
        await Compare(outcome.Closures.Where(closure => closure.Change is BrepStitchChange.EdgeMerge), rows, 1, 0);

        var pairs = Enumerable.Range(0, outcome.Body.Edges.Length)
            .Select(index => outcome.Body.GetRadialEdgeUses(new(index)).ToArray())
            .Where(uses => uses.Length == 2)
            .Select(uses =>
            {
                var a = order[uses[0].Face.Index];
                var b = order[uses[1].Face.Index];
                return 10 * Math.Min(a, b) + Math.Max(a, b);
            }).Order().ToArray();
        await Assert.That(pairs.SequenceEqual(reference[key + "-pairs"].Select(value => (int)value))).IsTrue()
            .Because($"Input {string.Join(", ", order)} gave pairs {string.Join(", ", pairs)}");
    }

    /// <summary>Chooses a weld or collapse from the common edges, their length and incidence.</summary>
    [Test]
    [Arguments("short", true)]
    [Arguments("disabled", false)]
    [Arguments("long", true)]
    [Arguments("double", true)]
    [Arguments("manifold", true)]
    public async Task Should_distinguish_common_edge_collapse_from_vertex_glue(string kind, bool squeeze)
    {
        var reference = await ReadReference();
        var key = "common-" + kind;
        var source = CreateCommonEdgeBody(kind);
        var options = new BrepAdvancedStitchOptions(SqueezeSmallEdges: squeeze, SplitEdgesAtVertices: false);
        var outcome = BrepStitcher.StitchAdvanced(source, 2e-5, options);
        await CheckTopology(outcome.Body, reference[key + "-topology"]);

        if (kind == "long")
        {
            var body = outcome.Body;
            var closedEdge = body.Edges.ToArray().Single(edge => edge.StartVertex == edge.EndVertex);
            await Assert.That(closedEdge.Curve.Evaluate(.5).Y).IsLessThan(-.2);
            await Assert.That(body.GetVertex(closedEdge.StartVertex!.Value).Tolerance).IsEqualTo(reference[key][3]).Within(1e-12);
        }
        if (kind is "short" or "long")
        {
            var reported = BrepStitcher.StitchAndOrientWithReport(source);
            await CheckTopology(reported.Body, reference[key + "-topology"]);
            await Compare(reported.Closures, reference[key].Chunk(5).ToArray(), kind == "short" ? 2 : 0, .00055);
            await Assert.That(reported.Closures.Single().Change is BrepStitchChange.ShortEdgeCollapse).IsEqualTo(kind == "short");
        }
    }

    /// <summary>Closes the touching hole sweep with a distinct rail for each visit to the shared point.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_sweep_a_point_touching_hole_in_each_profile_order(int variant)
    {
        var reference = await ReadReference();
        Point3d[] outline = [default, new(10, 0, 0), new(10, 6, 0), new(0, 6, 0), new(0, 3, 0)];
        Point3d[] hole = [new(0, 3, 0), new(2, 3.5, 0), new(2, 2.5, 0)];
        var segments = DirectedPolygon(outline, variant == 1).Concat(DirectedPolygon(hole, variant == 2)).ToArray();
        for (var turn = 0; turn < segments.Length; turn++)
        {
            var expected = reference[$"wr591-{variant}-{turn}"];
            var curves = segments.Skip(turn).Concat(segments.Take(turn)).ToArray();
            var body = BrepPrimitives.CreateLinearSweep(curves, new(0, 0, 1), 2);

            await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[0]).Because($"Variant {variant}, rotation {turn}");
            await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]).Because($"Variant {variant}, rotation {turn}");
            await Assert.That(body.Faces.Length).IsEqualTo((int)expected[2]).Because($"Variant {variant}, rotation {turn}");
            var manifold = Enumerable.Range(0, body.Edges.Length).Count(index => body.GetRadialEdgeUses(new(index)).Length == 2);
            await Assert.That(manifold).IsEqualTo((int)expected[3]);
            await Assert.That(body.Faces.ToArray().Count(face => face.Loops.Length == 1)).IsEqualTo((int)expected[4]);
            await Assert.That(body.IsManifoldSolid).IsEqualTo(expected[5] == 1);
            await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[6]).Within(1e-8);
            await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[7]).Within(1e-8);
            await Assert.That(body.CheckBrep(BrepValidationLevel.Geometry).IsValid).IsTrue();
        }
    }

    private static IEnumerable<BSplineCurve> DirectedPolygon(Point3d[] points, bool reversed)
    {
        for (var i = 0; i < points.Length; i++)
        {
            var a = points[i];
            var b = points[(i + 1) % points.Length];
            yield return (reversed ? new LineSegment3d(b, a) : new LineSegment3d(a, b)).ToBSplineCurve();
        }
    }

    private static Brep CreateRadialSheet(int direction)
    {
        Vector3d[] rays = [new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0), new(0, -1, 0)];
        var end = rays[direction].AsPoint();
        var sheet = BrepPrimitives.CreatePlanarFaces(Polygon([default, end, end with { Z = 2 }, new(0, 0, 2)]), 1e-7);
        return WithZones(sheet);
    }

    private static Brep CreateCommonEdgeBody(string kind)
    {
        const double gap = .00055;
        Point3d a = default;
        Point3d b = new(gap, 0, 0);
        Brep source;
        if (kind == "double")
        {
            source = BrepPrimitives.CreatePlanarFaces([
                Quadratic(a, new(gap / 2, -.0003, 0), b), Quadratic(b, new(gap / 2, .0003, 0), a)
            ], 1e-7);
        }
        else if (kind == "manifold")
        {
            var above = BrepPrimitives.CreatePlanarFaces(Polygon([a, b, new(0, 1, 0)]), 1e-7);
            var below = BrepPrimitives.CreatePlanarFaces(Polygon([b, a, new(0, -1, 0)]), 1e-7);
            source = BrepStitcher.StitchAndOrient([above, below]);
        }
        else
        {
            var boundary = Polygon([a, b, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)]);
            if (kind == "long")
                boundary[0] = Quadratic(a, new(0, -.5, 0), b);
            source = BrepPrimitives.CreatePlanarFaces(boundary, 1e-7);
        }
        return WithZones(source, .0003, Gap);
    }

    private static BSplineCurve Quadratic(Point3d a, Point3d b, Point3d c) => new(2, [a, b, c], [0, 0, 0, 1, 1, 1]);
}
