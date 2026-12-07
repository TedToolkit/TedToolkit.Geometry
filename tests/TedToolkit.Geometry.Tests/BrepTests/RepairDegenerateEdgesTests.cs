using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RepairDegenerateEdgesTests
{
    /// <summary>Checks reverse-order topology repair, wire head transfer, closed deletion, and terminal refusal.</summary>
    [Test]
    [Arguments("short-chain")]
    [Arguments("single-terminal")]
    [Arguments("closed-wire")]
    public async Task Should_match_native_degenerate_edge_edits(string name)
    {
        var expected = await SolidCoreReference.ReadObservations("healing_topology", "TEDTOOLKIT_HEALING_TOPOLOGY_REFERENCE");
        var source = HealingTopologyCases.Create(name);
        var result = source.RepairDegenerateEdges();
        var removedVertices = result.Edits.Where(edit => edit.Removed.HasValue).Select(edit => edit.Removed!.Value.Index).ToHashSet();
        var removedEdges = result.Edits.Select(edit => edit.Edge.Index).ToHashSet();
        var vertexSources = Enumerable.Range(0, source.Vertices.Length).Where(i => !removedVertices.Contains(i)).ToArray();
        var edgeSources = Enumerable.Range(0, source.Edges.Length).Where(i => !removedEdges.Contains(i)).ToArray();
        await HealingTopologyCases.CompareNumbers(result.Edits.Select(edit => edit.Edge.Index).Concat(result.RefusedEdges.Select(e => e.Index))
            .Order().Select(i => (double)i), expected[$"{name}-candidates"], "candidate edges");
        double[] outcome = [result.RefusedEdges.IsEmpty ? 0 : 1, result.Body.Edges.Length, result.Body.Vertices.Length, .. edgeSources.Select(i => (double)i)];
        await HealingTopologyCases.CompareNumbers(outcome, expected[$"{name}-result"], "edit outcome");
        await HealingTopologyCases.CompareTopology(result.Body, vertexSources, edgeSources, expected, name);
        if (name == "short-chain")
        {
            await Assert.That(result.Edits.Select(edit => edit.Edge.Index).SequenceEqual([1, 0])).IsTrue();
            await Assert.That(ReferenceEquals(result.Body.Edges[0].Curve, source.Edges[2].Curve)).IsTrue();
        }
        if (name == "closed-wire")
            await Assert.That(result.Body.Shells[0].Vertex).IsEqualTo(new BrepVertexId(0));
        var portable = BrepOperations.RepairDegenerateEdges(BrepConverter.ToRecord(source));
        await Assert.That(portable.Edits.SequenceEqual(result.Edits)).IsTrue();
        await HealingTopologyCases.CompareTopology(BrepConverter.ToKernel(portable.Body, validateTopology: true),
            vertexSources, edgeSources, expected, name);
        await Assert.That(() => source.RepairDegenerateEdges(new(canceled: true))).Throws<OperationCanceledException>();
    }
}
