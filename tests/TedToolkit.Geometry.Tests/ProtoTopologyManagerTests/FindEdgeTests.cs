namespace TedToolkit.Geometry.Tests;

internal sealed class FindEdgeTests
{
    /// <summary>Compares endpoint matching, geometric lookup, and source identity with the pinned proto-edge search.</summary>
    [Test]
    [Arguments("reverse-identical")]
    [Arguments("same-shape")]
    [Arguments("different-shape")]
    [Arguments("different-ends")]
    public async Task Should_match_native_candidates(string name)
    {
        var topology = new ProtoTopologyManager(.01);
        var a = topology.AddVertex(default, 1e-5);
        var b = topology.AddVertex(new(2, 0, 0), 1e-5);
        var c = topology.AddVertex(new(3, 0, 0), 1e-5);
        var first = FaceContact();
        var second = FaceContact();
        var alternate = FaceContact();
        var line = new LineSegment3d(default, new(2, 0, 0));
        var edge = topology.AddEdge(new ProtoEdge(line, new(0, 1), a, b)
        {
            Definition = new(1e-5, new ProtoEdgeSources(first, second)),
        });
        ProtoEdge query = name switch
        {
            "reverse-identical" => new(new LineSegment3d(line.End, line.Start), new(0, 1), b, a),
            "different-shape" => new(new LineSegment3d(new(0, .03, 0), new(2, .03, 0)), new(0, 1), a, b),
            "different-ends" => new(line, new(0, 1), a, c),
            _ => new(line, new(0, 1), a, b),
        };
        query = query with { Definition = new(1e-5, new ProtoEdgeSources(name == "same-shape" ? alternate : first, second)) };

        var match = topology.FindEdge(query);
        var expected = (await CurvatureSampleReference.Read())[$"proto-edge-lookup-{name}"];
        await Assert.That(match?.Edge == edge).IsEqualTo(expected[0] == 1);
        await Assert.That(match?.IdenticalDefinition == true).IsEqualTo(expected[1] == 1);
    }

    /// <summary>Appends a distinct source definition with its authored chart and skips later repetitions of that definition.</summary>
    [Test]
    public async Task Should_reuse_the_first_edge_and_preserve_reverse_trim_parameters()
    {
        var topology = new ProtoTopologyManager(.01);
        var a = topology.AddVertex(default, 1e-5);
        var b = topology.AddVertex(new(2, 0, 0), 1e-5);
        var first = FaceContact();
        var second = FaceContact();
        var other = FaceContact();
        var fwd = new LineSegment3d(default, new(2, 0, 0));
        var rev = new Line3d(new(12, 0, 0), new(-1, 0, 0));
        ICurve2d trim = new Line2d(new(12, 0), new(-1, 0));
        ProtoEdge root = new(fwd, new(0, 1), a, b) { Definition = new(1e-5, new ProtoEdgeSources(first, second)) };
        ProtoEdge candidate = new(rev, new(10, 12), b, a)
        {
            Definition = new(2e-5, new ProtoEdgeSources(other, second), trim), Tolerance = 2e-5,
        };
        var initial = topology.FindOrAddEdge(root);
        var added = topology.FindOrAddEdge(candidate);
        var repeated = topology.FindOrAddEdge(candidate);

        await Assert.That(initial.IsNew).IsTrue();
        await Assert.That(added).IsEqualTo((initial.Edge, false));
        await Assert.That(repeated).IsEqualTo((initial.Edge, false));
        var kept = topology.GetEdge(initial.Edge);
        await Assert.That(kept.Tolerance).IsEqualTo(root.Tolerance);
        await Assert.That(kept.OtherCurves.Length).IsEqualTo(1);
        var definition = kept.OtherCurves.Span[0];
        await Assert.That(definition.IsReversed).IsTrue();
        await Assert.That(definition.Interval).IsEqualTo(candidate.Interval);
        await Assert.That(definition.Definition!.Value.Tolerance).IsEqualTo(2e-5);
        await Assert.That(definition.Definition!.Value.FirstTrim!.Evaluate(definition.Interval.Max)).IsEqualTo(default(Point2d));
        await Assert.That(topology.GetIncidentEdges(a).SequenceEqual([initial.Edge])).IsTrue();
    }

    private static ProtoBoundaryContact FaceContact()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        return new(body, new(default, 0, face: new(0)));
    }
}
