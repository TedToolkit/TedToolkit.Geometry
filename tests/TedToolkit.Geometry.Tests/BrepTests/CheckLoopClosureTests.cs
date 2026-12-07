namespace TedToolkit.Geometry.Tests;

internal sealed class CheckLoopClosureTests
{
    /// <summary>Compares closure and the reported junction on both sides for unequal zones and point loops.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    public async Task Should_match_the_native_spatial_loop_closure_decision(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-loop-closure-{scenario}"];
        var original = BrepFaceLoopValidationTests.MakeFace(scenario == 5 ? 7 : 12);
        var edges = original.Edges.ToArray();
        var vertices = original.Vertices.ToArray();
        var (end0, start1, end2, vertexRadius) = scenario switch
        {
            1 => (3e-5, 0d, 0d, 0d),
            2 => (2e-5, -2e-5, 0d, 1.5e-5),
            3 => (3.1e-5, 0d, 0d, 1.5e-5),
            4 => (6e-5, 0d, 5e-5, 0d),
            _ => (0d, 0d, 0d, 0d),
        };
        vertices[1] = vertices[1] with { Tolerance = vertexRadius };
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var a = vertices[edge.StartVertex!.Value.Index].Point;
            var b = vertices[edge.EndVertex!.Value.Index].Point;
            var zone = scenario == 4 && i >= 2 ? 3e-6 : scenario is 1 or 4 ? 2e-5 : 1e-5;
            edges[i] = edge with
            {
                Curve = new LineSegment3d(a with { Z = i == 1 ? start1 : 0 }, b with { Z = i == 0 ? end0 : i == 2 ? end2 : 0 }),
                Tolerance = zone,
            };
        }
        var body = new Brep(vertices, edges, original.Loops.ToArray(), original.Faces.ToArray(), original.Shells.ToArray(),
            original.Regions.ToArray(), original.Tolerance);
        var loop = body.Faces[0].Loops[scenario == 5 ? 1 : 0];
        for (var side = 0; side < 2; side++)
        {
            var use = new BrepFaceUse(new(0), side != 0);
            var result = body.CheckLoopClosure(use, loop);
            var row = 3 * side;
            await Assert.That(result.Status).IsEqualTo(native[row] != 0 ? BrepLoopClosureStatus.Closed : BrepLoopClosureStatus.Open);
            await Assert.That(result.Gap).IsEqualTo(native[row + 1]).Within(1e-12);
            await Assert.That(result.Tolerance).IsEqualTo(native[row + 2]).Within(1e-12);
            if (scenario == 4)
                await Assert.That(body.GetLoopTrim(use, loop, result.TrimIndex!.Value).Edge)
                    .IsEqualTo(new BrepEdgeId(side == 0 ? 2 : 3));
        }
    }

    /// <summary>Ignores the singular UV trim proxies at both sphere poles when checking spatial closure.</summary>
    [Test]
    public async Task Should_close_the_sphere_meridian_loop()
    {
        var body = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var face = body.Faces[0];
        var loop = face.Loops[0];
        var check = body.CheckLoopClosure(new(new(0), false), loop);

        await Assert.That(check.Status).IsEqualTo(BrepLoopClosureStatus.Closed);
        await Assert.That(check.Gap).IsEqualTo(0);
    }
}
