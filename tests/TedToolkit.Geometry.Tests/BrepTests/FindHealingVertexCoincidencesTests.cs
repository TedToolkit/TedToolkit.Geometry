using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class FindHealingVertexCoincidencesTests
{
    // SolidCore 0c742e1d geom/hash_table.rs::map_point_to_voxel, add and
    // geom/extent3d.rs::is_point_on_boundary. A flat axis maps 0/0 to cell zero.
    // The lower side wins a tie, so such an axis introduces no second placement.
    // An actual shared plane still contributes a second comparison to the bin.
    [Test]
    [Arguments("cluster", 4, 3)]
    [Arguments("strict", 5, 1)]
    [Arguments("cell-boundary", 5, 2)]
    [Arguments("diagonal-boundary", 5, 2)]
    [Arguments("wire-join", 5, 2)]
    [Arguments("wire-retrim", 5, 2)]
    [Arguments("point-wire", 5, 1)]
    [Arguments("disjoint-pairs", 4, 4)]
    public async Task Should_match_native_voxel_traversal(string name, int bucket, int comparisons)
    {
        // The fixed grid mapping changes the number of comparisons. The
        // same unique candidates retain their traversal order on these inputs.
        double[] orderedPairs = name switch
        {
            "cluster" => [0, 2, 0, 1, 2, 1],
            "strict" => [],
            "cell-boundary" or "diagonal-boundary" => [1, 2],
            "wire-join" or "wire-retrim" => [0, 2],
            "point-wire" => [0, 1],
            "disjoint-pairs" => [3, 4, 0, 2, 0, 1, 2, 1],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var histogram = new double[11];
        histogram[bucket] = comparisons;
        var source = HealingTopologyCases.Create(name);
        var analysis = source.FindHealingVertexCoincidences();
        await HealingTopologyCases.CompareNumbers(analysis.Pairs.SelectMany(pair => new double[] { pair.First.Index, pair.Second.Index }),
            orderedPairs, "candidate order");
        await HealingTopologyCases.CompareNumbers(analysis.GapHistogram.Select(count => (double)count),
            histogram, "voxel gap histogram");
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
