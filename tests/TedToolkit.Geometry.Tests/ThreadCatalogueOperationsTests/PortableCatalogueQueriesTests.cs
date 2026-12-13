using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableCatalogueQueriesTests
{
    /// <summary>Verifies representative designations and ISO 7-1 mates in catalogue order.</summary>
    [Test]
    public async Task Should_list_designations_in_catalogue_order_for_each_side()
    {
        var unified = ThreadCatalogueOperations.GetDesignations(ThreadItemRecord.Unc);
        var pipe = ThreadCatalogueOperations.GetDesignations(ThreadItemRecord.BsptR);
        var external = ThreadCatalogueOperations.GetDesignations(ThreadItemRecord.BsptR, ThreadSideRecord.External);
        var internalMates = ThreadCatalogueOperations.GetDesignations(ThreadItemRecord.BsptR, ThreadSideRecord.Internal);

        await Assert.That(unified.Take(2).SequenceEqual(new[] { "#1-64 UNC", "#2-56 UNC" })).IsTrue();
        await Assert.That(unified.Contains("1/4-20 UNC")).IsTrue();
        await Assert.That(pipe.Take(2).SequenceEqual(new[] { "R 1/16", "R 1/8" })).IsTrue();
        await Assert.That(external.SequenceEqual(pipe)).IsTrue();
        await Assert.That(internalMates.Length).IsEqualTo(30);
        await Assert.That(internalMates.Take(4).SequenceEqual(new[] { "Rc 1/16", "Rp 1/16", "Rc 1/8", "Rp 1/8" })).IsTrue();
        await Assert.That(ThreadCatalogueOperations.GetDesignations(ThreadItemRecord.Custom).IsEmpty).IsTrue();
    }

    /// <summary>Verifies exact listed spelling and absent or off-list sizes.</summary>
    [Test]
    [Arguments(ThreadItemRecord.IsoMetricCoarse, 8.0, 1.25, "M8")]
    [Arguments(ThreadItemRecord.IsoMetricCoarse, 8.5, 1.0, null)]
    [Arguments(ThreadItemRecord.IsoMetricFine, 8.0000000005, 1.0, "M8x1")]
    [Arguments(ThreadItemRecord.IsoMetricFine, 8.0000000015, 1.0, null)]
    [Arguments(ThreadItemRecord.Custom, 8.0, 1.0, null)]
    public async Task Should_find_only_a_listed_size_with_matching_dimensions(ThreadItemRecord item, double major, double pitch,
        string? expected)
    {
        var found = ThreadCatalogueOperations.TryFindSizeMillimetres(item, major, pitch, out var designation);

        await Assert.That(found).IsEqualTo(expected is not null);
        await Assert.That(designation).IsEqualTo(expected);
    }

    /// <summary>Verifies coarsest-first ordering and the millimetre lookup boundary.</summary>
    [Test]
    public async Task Should_list_sizes_at_the_requested_diameter_in_descending_pitch_order()
    {
        var sizes = ThreadCatalogueOperations.GetSizesAtMajorDiameterMillimetres(ThreadItemRecord.IsoMetricFine, 8.0000000005);
        var absent = ThreadCatalogueOperations.GetSizesAtMajorDiameterMillimetres(ThreadItemRecord.IsoMetricFine, 8.0000000015);

        await Assert.That(sizes.SequenceEqual(new[] { "M8x1", "M8x0.75" })).IsTrue();
        await Assert.That(absent.IsEmpty).IsTrue();
    }

    /// <summary>Verifies the coarse-series maximum and absence for a series with no sizes.</summary>
    [Test]
    public async Task Should_report_the_largest_listed_major_diameter_when_one_exists()
    {
        var coarse = ThreadCatalogueOperations.GetLargestMajorDiameterMillimetres(ThreadItemRecord.IsoMetricCoarse);
        var custom = ThreadCatalogueOperations.GetLargestMajorDiameterMillimetres(ThreadItemRecord.Custom);

        await Assert.That(coarse).IsEqualTo((double?)68.0);
        await Assert.That(custom).IsNull();
    }
}
