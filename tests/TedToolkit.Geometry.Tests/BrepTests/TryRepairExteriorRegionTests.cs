using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TryRepairExteriorRegionTests
{
    /// <summary>Checks region-count rules, outside-ray correction, circular ordering, and portable B-rep repair.</summary>
    [Test]
    [Arguments("no-regions")]
    [Arguments("two-empty-regions")]
    [Arguments("unmarked-sheet")]
    [Arguments("sheet")]
    [Arguments("box")]
    [Arguments("void-interior")]
    [Arguments("wrong-exterior")]
    [Arguments("wrong-head")]
    [Arguments("cylinder")]
    [Arguments("multi-void")]
    [Arguments("multi-solid")]
    public async Task Should_match_native_exterior_repair(string name)
    {
        var native = await SolidCoreReference.ReadObservations("healing_regions", "TEDTOOLKIT_HEALING_REGIONS_REFERENCE");
        var before = native[$"{name}-before"];
        var fixture = HealingRegionCases.Create(name, before);
        var expected = native[$"{name}-result"][0] == 1;
        var exteriorMarkedSolid = name == "multi-solid";

        await Assert.That(fixture.Body.TryRepairExteriorRegion(out var repaired, exteriorMarkedSolid)).IsEqualTo(expected);
        await HealingTopologyCases.CompareNumbers(fixture.ReadRegions(repaired), native[$"{name}-after"], "repaired regions");
        await HealingTopologyCases.CompareNumbers(fixture.ReadRegions(fixture.Body), before, "source regions");
        if (expected)
        {
            await Assert.That(repaired.CheckTopology()).IsEmpty();
            await Assert.That(repaired.TryRepairExteriorRegion(out var repeated)).IsTrue();
            await Assert.That(ReferenceEquals(repeated, repaired)).IsTrue();
        }
        else
            await Assert.That(ReferenceEquals(repaired, fixture.Body)).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(fixture.Body);
        await Assert.That(BrepOperations.TryRepairExteriorRegion(record, out var published, exteriorMarkedSolid)).IsEqualTo(expected);
        if (expected)
        {
            var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published))!;
            var restored = BrepConverter.ToKernel(exchanged, validateTopology: true);
            if (name == "multi-void")
            {
                // Record export orders enclosing shells from the declared exterior.
                await Assert.That(ReferenceEquals(record, published)).IsTrue();
                var portableInput = BrepConverter.ToKernel(record);
                await HealingTopologyCases.CompareNumbers(fixture.ReadRegions(restored), fixture.ReadRegions(portableInput), "unchanged record regions");
            }
            else
                await HealingTopologyCases.CompareNumbers(fixture.ReadRegions(restored), native[$"{name}-after"], "record regions");
        }
        else
            await Assert.That(ReferenceEquals(record, published)).IsTrue();
        await Assert.That(() => fixture.Body.TryRepairExteriorRegion(out _, cancellationToken: new(canceled: true)))
            .Throws<OperationCanceledException>();
    }
}
