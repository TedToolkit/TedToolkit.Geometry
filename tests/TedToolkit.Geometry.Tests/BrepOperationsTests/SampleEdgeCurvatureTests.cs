using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SampleEdgeCurvatureTests
{
    /// <summary>Checks record ordering, a trimmed spline, its closed counterpart, and the chart of a bare circular edge.</summary>
    [Test]
    [Arguments("open", 0)]
    [Arguments("closed", 1)]
    [Arguments("circle", 2)]
    public async Task Should_match_the_pinned_edge_by_record_order(string name, int index)
    {
        var samples = BrepOperations.SampleEdgeCurvature(PortableCurvatureGeometry.Edges(), new(index), 5);
        await CurvatureSampleReference.Check($"ops-curvature-edge-{name}", samples);
    }

    /// <summary>Checks rejection of an unknown edge or station count outside the native range.</summary>
    [Test]
    public async Task Should_reject_bad_edge_indices_and_sample_counts()
    {
        var body = PortableCurvatureGeometry.Edges();
        var reference = (await CurvatureSampleReference.Read())["ops-curvature-edge-invalid"];
        await Assert.That(reference.All(flag => flag == 1)).IsTrue();
        Action badIndex = () => BrepOperations.SampleEdgeCurvature(body, new(3), 5);
        Action tooFew = () => BrepOperations.SampleEdgeCurvature(body, new(0), 1);
        Action tooMany = () => BrepOperations.SampleEdgeCurvature(body, new(0), 2001);
        await Assert.That(badIndex).Throws<ArgumentOutOfRangeException>();
        await Assert.That(tooFew).Throws<ArgumentOutOfRangeException>();
        await Assert.That(tooMany).Throws<ArgumentOutOfRangeException>();
    }
}
