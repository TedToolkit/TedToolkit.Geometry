namespace TedToolkit.Geometry.Tests;

internal sealed class SplitEdgeTests
{
    private const double Tolerance = 1e-5;

    /// <summary>Ports the native checks at the edge end and inside the larger no-split zone of a definition.</summary>
    [Test]
    [Arguments("end")]
    [Arguments("near-end")]
    [Arguments("definition-zone")]
    public async Task Should_keep_the_edge_whole_when_no_definition_splits(string name)
    {
        var row = (await CurvatureSampleReference.Read())[$"proto-edge-split-{name}"];
        var topology = new ProtoTopologyManager(.01, Tolerance);
        var edge = AddLine(topology, out var start, out var end);
        var before = topology.GetEdge(edge);

        var split = topology.SplitEdge(edge, row[0]);

        await Assert.That(split is null).IsEqualTo(row[1] == 1);
        await Assert.That(topology.GetIncidentEdges(end).Length).IsEqualTo((int)row[2]);
        await Assert.That(topology.GetEdge(edge).OtherCurves.Length + 1).IsEqualTo((int)row[3]);
        await Assert.That(topology.GetEdge(edge)).IsEqualTo(before);
        await Assert.That(topology.VertexIds.SequenceEqual([start, end])).IsTrue();
        await Assert.That(topology.GetIncidentEdges(start).SequenceEqual([edge])).IsTrue();
    }

    /// <summary>Ports the upper-interval regression and keeps a wide, unsplit definition intact on the lower edge.</summary>
    [Test]
    public async Task Should_keep_the_original_maximum_and_preserve_a_refused_definition()
    {
        var row = (await CurvatureSampleReference.Read())["proto-edge-split-mixed"];
        var topology = new ProtoTopologyManager(.01, Tolerance);
        var wide = new ProtoEdgeCurve(new LineSegment3d(default, new(2, 0, 0)), new(0, 1))
        {
            Definition = new(10 * Tolerance),
        };
        var edge = AddLine(topology, out var start, out var end, secondary: [wide]);

        var split = topology.SplitEdge(edge, row[0])!.Value;

        var lower = topology.GetEdge(edge);
        var upper = topology.GetEdge(split.UpperEdge);
        await Assert.That(lower.Interval.Min).IsEqualTo(row[1]);
        await Assert.That(lower.Interval.Max).IsEqualTo(row[2]);
        await Assert.That(upper.Interval.Min).IsEqualTo(row[3]);
        await Assert.That(upper.Interval.Max).IsEqualTo(row[4]);
        await Assert.That(lower.OtherCurves.Length + 1).IsEqualTo((int)row[5]);
        await Assert.That(upper.OtherCurves.Length + 1).IsEqualTo((int)row[6]);
        await Assert.That(lower.OtherCurves.Span[0].Interval).IsEqualTo(new ParameterInterval(row[7], row[8]));
        await Assert.That(lower.OtherCurves.Span[0]).IsEqualTo(wide);
        await Assert.That(lower.End == split.Vertex && upper.Start == split.Vertex).IsEqualTo(row[9] == 1);
        await Assert.That(upper.End == end).IsEqualTo(row[10] == 1);
        await Assert.That(topology.GetIncidentEdges(split.Vertex).Length).IsEqualTo((int)row[11]);
        await Assert.That(topology.GetIncidentEdges(end).Length).IsEqualTo((int)row[12]);
        await Assert.That(topology.GetIncidentEdges(end).SequenceEqual([split.UpperEdge])).IsTrue();
        await Assert.That(topology.GetIncidentEdges(start).SequenceEqual([edge])).IsTrue();
    }

    /// <summary>Checks reversed definitions and trim curves that use a different chart from the guide.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_the_reversed_chart_and_keep_its_trim(bool refusePrimary)
    {
        var topology = new ProtoTopologyManager(.01, Tolerance);
        var reverse = new Line3d(new(12, 0, 0), new(-1, 0, 0));
        ICurve2d trim = new Line2d(new(12, 0), new(-1, 0));
        var first = FaceContact();
        var second = FaceContact();
        var reversed = new ProtoEdgeCurve(reverse, new(10, 12), true) { Definition = new(Tolerance, new(first, second), trim) };
        var edge = AddLine(topology, out _, out _, new(refusePrimary ? .1 : Tolerance), [reversed]);
        var vertex = topology.AddVertex(new(1.5, 0, 0), Tolerance);
        var face = topology.AddCoincidentFace((first.Body, new(0)), (second.Body, new(0)));
        topology.RelateCoincidentFace(edge, face);
        var related = AddLine(topology, out _, out _);
        topology.RelateOverlappingEdges(edge, related);

        var split = topology.SplitEdge(edge, .75)!.Value;

        var lower = topology.GetEdge(edge);
        var upper = topology.GetEdge(split.UpperEdge);
        await Assert.That(split.Vertex).IsEqualTo(vertex);
        await Assert.That(lower.Interval).IsEqualTo(new ParameterInterval(0, .75));
        await Assert.That(upper.Interval).IsEqualTo(new ParameterInterval(.75, 1));
        await Assert.That(lower.PrimaryCurve.Interval).IsEqualTo(new ParameterInterval(0, refusePrimary ? 1 : .75));
        await Assert.That(lower.OtherCurves.Span[0].Interval).IsEqualTo(new ParameterInterval(10.5, 12));
        var reversedUpper = refusePrimary ? upper.PrimaryCurve : upper.OtherCurves.Span[0];
        await Assert.That(reversedUpper.Interval).IsEqualTo(new ParameterInterval(10, 10.5));
        await Assert.That(reversedUpper.IsReversed).IsTrue();
        await Assert.That(reversedUpper.Definition!.Value.FirstTrim!.Evaluate(10.5)).IsEqualTo(new Point2d(1.5, 0));
        await Assert.That(topology.GetDefinitions(vertex).Length).IsEqualTo(refusePrimary ? 1 : 2);
        await Assert.That(topology.GetDefinitions(vertex)[refusePrimary ? 0 : 1].First!.Value.Witness.Point)
            .IsEqualTo(new Point3d(1.5, 0, 0));
        await Assert.That(upper.StartDefinition).IsEqualTo(lower.EndDefinition);
        await Assert.That(topology.GetCoincidentEdges(face).SequenceEqual([edge, split.UpperEdge])).IsTrue();
        await Assert.That(topology.GetOverlappingEdges(edge).SequenceEqual([related])).IsTrue();
        await Assert.That(topology.GetOverlappingEdges(split.UpperEdge).IsEmpty).IsTrue();
    }

    private static ProtoEdgeId AddLine(ProtoTopologyManager topology, out ProtoVertexId start, out ProtoVertexId end,
        ProtoEdgeDefinitionInfo? definition = null, ProtoEdgeCurve[]? secondary = null)
    {
        start = topology.AddVertex(default, Tolerance);
        var point = new Point3d(2, 0, 0);
        end = topology.AddVertex(point, Tolerance);
        return topology.AddEdge(new ProtoEdge(new LineSegment3d(default, point), new(0, 1), start, end)
        {
            Tolerance = Tolerance, Definition = definition, OtherCurves = secondary,
        });
    }

    private static ProtoBoundaryContact FaceContact()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        return new(body, new(default, 0, face: new(0)));
    }
}
