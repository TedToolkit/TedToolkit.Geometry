using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TryClassifyNestedRegionsTests
{
    /// <summary>Compares void parity and enclosing-shell order for cavities, islands, and disjoint material regions.</summary>
    [Test]
    [Arguments("nested-cavity")]
    [Arguments("nested-island")]
    [Arguments("nested-disjoint")]
    [Arguments("nested-sheet")]
    [Arguments("nested-wrong-head")]
    public async Task Should_match_native_nested_region_classification(string name)
    {
        var native = await SolidCoreReference.ReadObservations("healing_regions", "TEDTOOLKIT_HEALING_REGIONS_REFERENCE");
        var before = native[$"{name}-before"];
        var fixture = HealingRegionCases.Create(name, before);
        var expected = native[$"{name}-result"][0] == 1;
        await Assert.That(fixture.Body.TryClassifyNestedRegions(out var result)).IsEqualTo(expected);
        await HealingTopologyCases.CompareNumbers(fixture.ReadRegions(result), native[$"{name}-after"], "classified regions");
        await HealingTopologyCases.CompareNumbers(fixture.ReadRegions(fixture.Body), before, "source regions");
        var record = BrepConverter.ToRecordWithRadialUses(fixture.Body);
        await Assert.That(BrepOperations.TryClassifyNestedRegions(record, out var classified)).IsEqualTo(expected);
        if (expected)
        {
            await Assert.That(result.CheckTopology()).IsEmpty();
            await Assert.That(result.TryClassifyNestedRegions(out var repeated)).IsTrue();
            await Assert.That(ReferenceEquals(result, repeated)).IsTrue();
            var restored = BrepConverter.ToKernel(classified, validateTopology: true);
            await HealingTopologyCases.CompareNumbers(fixture.ReadRegions(restored), native[$"{name}-after"], "record regions");
        }
        else
        {
            await Assert.That(ReferenceEquals(result, fixture.Body)).IsTrue();
            await Assert.That(ReferenceEquals(classified, record)).IsTrue();
        }
        await Assert.That(() => fixture.Body.TryClassifyNestedRegions(out _, new(canceled: true))).Throws<OperationCanceledException>();
    }
}
