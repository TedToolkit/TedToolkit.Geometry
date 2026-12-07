using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ImprintClosedFaceSectionsTests
{
    private static readonly BrepFaceId Face = new(0);
    private const double Tolerance = 1e-5;

    /// <summary>Compares a circular face imprint in both directions and checks its Record and area invariants.</summary>
    [Test]
    [Arguments(false, "forward")]
    [Arguments(true, "reverse")]
    public async Task Should_replace_one_vertex_loop_with_a_shared_closed_edge(bool reverse, string direction)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var first = BrepPrimitives.CreatePlanarRectangle(plane, new Bounds2d(-2, -2, 2, 2));
        var second = BrepPrimitives.CreatePlanarRectangle(plane, new Bounds2d(-2, -2, 2, 2));
        if (!BSplineCurve.TryCreateCircle(default, 1, out var circle))
            throw new InvalidOperationException("The unit circle could not be constructed.");
        var uv = reverse ? circle.Reverse() : circle;
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var result = graph.RelateFaceIntersection(uv, Trace(first, uv), Trace(second, uv), Tolerance);
        await Assert.That(result.Edges.Length).IsEqualTo(1);
        var proto = result.Edges.Span[0];
        var expected = (await CurvatureSampleReference.Read())[$"closed-face-section-{direction}"];

        var edit = graph.ImprintFaceSections(first, result.Edges.Span);

        var body = edit.Body;
        var id = edit.Edges[(proto, false)];
        var edge = body.GetEdge(id);
        await Assert.That(edge.StartVertex).IsEqualTo(edge.EndVertex);
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[2]);
        var uses = body.GetRadialEdgeUses(id).ToArray();
        await Assert.That(uses.Length).IsEqualTo((int)expected[3]);
        await Assert.That(uses.Single(use => use.Face.Index == 1).IsUpper).IsEqualTo(reverse);
        var regions = Enumerable.Range(0, body.Faces.Length).Select(i =>
            (Loops: body.Faces[i].Loops.Length, Edges: body.GetFaceEdgeIds(new(i)).Length)).Order().ToArray();
        for (var i = 0; i < regions.Length; i++)
            await Assert.That(regions[i]).IsEqualTo(((int)expected[4 + 2 * i], (int)expected[5 + 2 * i]));
        await Assert.That(body.GetFaceArea(new(1))).IsEqualTo(Math.PI).Within(1e-6);
        await Assert.That(body.GetFaceArea(Face)).IsEqualTo(16 - Math.PI).Within(1e-6);
        await Assert.That(body.ClassifyFaceUv(Face, default).Location).IsEqualTo(BrepFacePointLocation.Outside);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology();
        var reloaded = BrepConverter.ToKernel(record);
        await Assert.That(reloaded.GetRadialEdgeUses(id).SequenceEqual(uses)).IsTrue();
        await Assert.That(reloaded.ClassifyFaceUv(new(1), default).Location).IsEqualTo(BrepFacePointLocation.Interior);
    }

    /// <summary>Moves an existing hole into the new inner face on a curved support.</summary>
    [Test]
    public async Task Should_reassign_an_enclosed_hole_after_a_closed_section()
    {
        var first = TrimmedFaceSilhouetteTests.HoledBowl();
        var second = new Brep(first.Vertices.ToArray(), first.Edges.ToArray(), first.Loops.ToArray(), first.Faces.ToArray(),
            first.Shells.ToArray(), first.Regions.ToArray());
        var uv = new BSplineCurve(1, [new(.3, .3, 0), new(.7, .3, 0), new(.7, .7, 0), new(.3, .7, 0), new(.3, .3, 0)],
            [0, 0, .25, .5, .75, 1, 1]);
        var trace = Trace(first, uv);
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var result = graph.RelateFaceIntersection(trace.Trace, trace, Trace(second, uv), Tolerance);

        var body = graph.ImprintFaceSections(first, result.Edges.Span).Body;

        await Assert.That(body.Faces.Length).IsEqualTo(2);
        await Assert.That(body.Faces[0].Loops.Length).IsEqualTo(2);
        await Assert.That(body.Faces[1].Loops.Length).IsEqualTo(2);
        await Assert.That(body.ClassifyFaceUv(new(1), new(.5, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(body.ClassifyFaceUv(new(1), new(.35, .5)).Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(body.ClassifyFaceUv(Face, new(.35, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(body.GetFaceArea(Face) + body.GetFaceArea(new(1))).IsEqualTo(first.GetFaceArea(Face)).Within(1e-6);
    }

    private static ProtoFaceTrace Trace(Brep body, BSplineCurve uv) => new(body, Face, new(body.GetFace(Face).Surface, uv));
}
