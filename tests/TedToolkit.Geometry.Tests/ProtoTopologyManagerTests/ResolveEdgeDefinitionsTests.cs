namespace TedToolkit.Geometry.Tests;

internal sealed class ResolveEdgeDefinitionsTests
{
    /// <summary>Compares topology-specific selection in both orders and checks promotion of a reversed definition.</summary>
    [Test]
    [Arguments("dominates", false)]
    [Arguments("dominates", true)]
    [Arguments("offset", false)]
    [Arguments("offset", true)]
    [Arguments("shifted", false)]
    [Arguments("shifted", true)]
    [Arguments("unrelated", false)]
    public async Task Should_match_the_native_exact_definition_choice(string name, bool reversedOrder)
    {
        var topology = new ProtoTopologyManager(.01);
        var first = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        var second = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        var unrelated = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        var a = topology.AddVertex(default, 1e-5);
        var b = topology.AddVertex(new(2, 0, 0), 1e-5);
        var onEdge = new ProtoBoundaryContact(first, new(new(1, 0, 0), 0, edge: new(0), edgeParameter: .5));
        var onFace = new ProtoBoundaryContact(name == "unrelated" ? unrelated : first, new(default, 0, face: new(0)));
        var onSecond = new ProtoBoundaryContact(second, new(default, 0, face: new(0)));
        var offset = name switch
        {
            "offset" => new Point3d(0, 3e-5, 0),
            "shifted" => new(.2, 0, 0),
            "unrelated" => default,
            _ => new(0, 5e-6, 0),
        };
        var exact = new LineSegment3d(default, new(2, 0, 0));
        var broad = new LineSegment3d(offset, offset.Along(new(1, 0, 0), 2));
        var domain = new ParameterInterval(0, 1);
        ProtoEdgeDefinitionInfo precise = new(1e-5, new ProtoEdgeSources(onEdge, onSecond));
        ProtoEdgeDefinitionInfo coarse = new(1e-5, new ProtoEdgeSources(onFace, onSecond));
        var input = reversedOrder
            ? new ProtoEdge(broad, domain, a, b) { Definition = coarse, OtherCurves = new[]
                { new ProtoEdgeCurve(new LineSegment3d(exact.End, exact.Start), domain, true) { Definition = precise } } }
            : new ProtoEdge(exact, domain, a, b) { Definition = precise, OtherCurves = new[]
                { new ProtoEdgeCurve(broad, domain) { Definition = coarse } } };
        var id = topology.AddEdge(input);

        var removed = topology.ResolveEdgeDefinitions(id);

        var native = (await CurvatureSampleReference.Read())[$"proto-definition-{name}"];
        var expected = (int)native[reversedOrder ? 1 : 0];
        await Assert.That(removed).IsEqualTo(expected == 0 ? 0 : 1);
        var result = topology.GetEdge(id);
        if (expected != 0)
        {
            await Assert.That(result.Definition!.Value.Sources!.Value.First.Witness.Edge.HasValue).IsTrue();
            await Assert.That(result.Start).IsEqualTo(reversedOrder ? b : a);
            await Assert.That(result.End).IsEqualTo(reversedOrder ? a : b);
            await Assert.That(result.OtherCurves.IsEmpty).IsTrue();
        }
        else
            await Assert.That(result.OtherCurves.Length).IsEqualTo(1);
        await Assert.That(topology.GetIncidentEdges(a).SequenceEqual([id])).IsTrue();
        await Assert.That(topology.GetIncidentEdges(b).SequenceEqual([id])).IsTrue();
    }

    /// <summary>Uses the five-tolerance sampled comparison for definitions that are not exactly placed.</summary>
    [Test]
    public async Task Should_apply_the_native_factor_to_nonexact_shapes()
    {
        var topology = new ProtoTopologyManager(.01);
        var first = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        var second = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        var a = topology.AddVertex(default, 1e-5);
        var b = topology.AddVertex(new(2, 0, 0), 1e-5);
        var onEdge = new ProtoBoundaryContact(first, new(new(1, 0, 0), 0, edge: new(0), edgeParameter: .5));
        var onFirst = new ProtoBoundaryContact(first, new(default, 0, face: new(0)));
        var onSecond = new ProtoBoundaryContact(second, new(default, 0, face: new(0)));
        var surface = new LineSegment3d(new(0, 3e-5, 0), new(2, 3e-5, 0));
        var spline = new BSplineCurve(2, [default, new(1, 0, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var id = topology.AddEdge(new ProtoEdge(spline, new(0, 1), a, b)
        {
            Definition = new(1e-5, new ProtoEdgeSources(onEdge, onSecond)),
            OtherCurves = new[] { new ProtoEdgeCurve(surface, new(0, 1))
                { Definition = new(1e-5, new ProtoEdgeSources(onFirst, onSecond)) } },
        });

        var result = topology.ResolveEdge(id);

        var native = (await CurvatureSampleReference.Read())["proto-definition-offset"];
        await Assert.That(result.Kind).IsEqualTo(ProtoLoopResolutionKind.Retained);
        await Assert.That(topology.GetEdge(id).OtherCurves.IsEmpty).IsEqualTo(native[2] == 2);
    }
}
