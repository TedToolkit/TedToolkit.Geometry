using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class FindHealingVertexCoincidencesTests
{
    /// <summary>Compares the order of unique candidates and repeated voxel comparisons with pinned Rust.</summary>
    [Test]
    [Arguments("cluster")]
    [Arguments("strict")]
    [Arguments("cell-boundary")]
    [Arguments("diagonal-boundary")]
    [Arguments("wire-join")]
    [Arguments("wire-retrim")]
    [Arguments("point-wire")]
    [Arguments("disjoint-pairs")]
    public async Task Should_match_native_voxel_traversal(string name)
    {
        var expected = await SolidCoreReference.ReadObservations("healing_topology", "TEDTOOLKIT_HEALING_TOPOLOGY_REFERENCE");
        var source = HealingTopologyCases.Create(name);
        var analysis = source.FindHealingVertexCoincidences();
        await HealingTopologyCases.CompareNumbers(analysis.Pairs.SelectMany(pair => new double[] { pair.First.Index, pair.Second.Index }),
            expected[$"{name}-pairs"], "candidate order");
        await HealingTopologyCases.CompareNumbers(analysis.GapHistogram.Select(count => (double)count),
            expected[$"{name}-histogram"], "voxel gap histogram");
        foreach (var pair in analysis.Pairs)
        {
            var first = source.GetVertex(pair.First);
            var second = source.GetVertex(pair.Second);
            await Assert.That(pair.Distance).IsLessThan(first.Tolerance + second.Tolerance);
        }
        var recordAnalysis = BrepOperations.FindHealingVertexCoincidences(BrepConverter.ToRecord(source));
        await Assert.That(recordAnalysis.Pairs.SequenceEqual(analysis.Pairs)).IsTrue();
        await Assert.That(recordAnalysis.GapHistogram.SequenceEqual(analysis.GapHistogram)).IsTrue();
    }
}
