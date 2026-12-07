using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class WireEdgeContractionTests
{
    /// <summary>Checks the pinned kernel's wire-shell anchor, endpoint refusals, and clustered contraction.</summary>
    [Test]
    [Arguments("head-middle")]
    [Arguments("head-end")]
    [Arguments("nonhead-end")]
    [Arguments("single")]
    [Arguments("cluster")]
    [Arguments("parallel")]
    public async Task Should_match_native_wire_end_and_shell_head_rules(string scenario)
    {
        var expected = (await SolidCoreReference.ReadObservations("wire_edge_contraction",
            "TEDTOOLKIT_WIRE_EDGE_CONTRACTION_REFERENCE"))[scenario];
        var body = CreateWire(scenario);
        var result = scenario == "cluster" ? body.CollapseShortEdges() : body.CollapseShortEdge(new(0));
        await Assert.That(result.Collapses.Count).IsEqualTo((int)expected[1]).Because(string.Join(", ", result.Refusals));
        await Assert.That(result.Collapses.Sum(collapse => collapse.ReendedEdges.Count)).IsEqualTo((int)expected[2]);
        await Assert.That(result.Collapses.Select(collapse => collapse.EdgeDistanceBound).DefaultIfEmpty().Max())
            .IsEqualTo(expected[3]).Within(1e-12);
        await Assert.That(result.Body.Edges.Length).IsEqualTo((int)expected[4]);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo((int)expected[5]);
        var edgeSources = Enumerable.Range(0, body.Edges.Length).Except(result.Collapses.Select(collapse => collapse.Edge.Index)).ToArray();
        await Assert.That(edgeSources[result.Body.Shells[0].WireEdges[0].Index]).IsEqualTo((int)expected[6]);
        if (expected[0] != 0)
        {
            await Assert.That(ReferenceEquals(result.Body, body)).IsTrue();
            await Assert.That(result.Refusals.Single().Kind).IsEqualTo(expected[0] == 2 ?
                BrepShortEdgeRefusalKind.Parallel : BrepShortEdgeRefusalKind.Topology);
            return;
        }

        await Assert.That(result.Refusals).IsEmpty();
        foreach (var edge in result.Body.Edges.ToArray())
        {
            await Assert.That(edge.Curve.Evaluate(edge.Interval.Min)).IsEqualTo(result.Body.GetVertex(edge.StartVertex!.Value).Point);
            await Assert.That(edge.Curve.Evaluate(edge.Interval.Max)).IsEqualTo(result.Body.GetVertex(edge.EndVertex!.Value).Point);
        }
        var record = BrepConverter.ToRecordWithRadialUses(result.Body);
        BrepConverter.ValidateRecord(record);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.Shells[0].WireEdges[0]).IsEqualTo(result.Body.Shells[0].WireEdges[0]);
        await Assert.That(restored.Shells[0].WireEdges.ToArray()).IsEquivalentTo(result.Body.Shells[0].WireEdges.ToArray());
        await Assert.That(restored.CheckTopology()).IsEmpty();
    }

    private static Brep CreateWire(string scenario)
    {
        var (positions, links, head) = scenario switch
        {
            "head-middle" => (new[] { 0d, .0003, 1, -1 }, new[] { (0, 1), (0, 3), (1, 2) }, 0),
            "head-end" => (new[] { 0d, .0003, 1 }, new[] { (0, 1), (1, 2) }, 0),
            "nonhead-end" => (new[] { 0d, .0003, 1 }, new[] { (0, 1), (1, 2) }, 1),
            "single" => (new[] { 0d, .0003 }, new[] { (0, 1) }, 0),
            "cluster" => (new[] { 0d, .0002, .0004, 1 }, new[] { (0, 1), (1, 2), (2, 3) }, 0),
            "parallel" => (new[] { 0d, .0003 }, new[] { (0, 1), (1, 0) }, 0),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };
        var vertices = positions.Select((x, i) => new BrepVertex(new(x, 0, 0))
        {
            Tolerance = i == 0 && scenario is "head-end" or "nonhead-end" ? 5e-4 : 1e-3,
        }).ToArray();
        var edges = links.Select(pair => new BrepEdge(new LineSegment3d(vertices[pair.Item1].Point, vertices[pair.Item2].Point),
            new(0, 1), new(pair.Item1), new(pair.Item2)) { Tolerance = 1e-3 }).ToArray();
        var shell = new BrepShell(new(0), [], [new(head), .. Enumerable.Range(0, edges.Length)
            .Where(i => i != head).Select(i => new BrepEdgeId(i))]);
        return new(vertices, edges, [], [], [shell], [new(true, [new(0)])]);
    }
}
