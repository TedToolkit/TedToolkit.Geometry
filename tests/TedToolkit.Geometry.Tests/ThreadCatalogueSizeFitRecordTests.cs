// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueSizeFitRecordTests
{
    /// <summary>Returns the selected designation or no size as recorded by the pinned catalogue fit probes.</summary>
    [Test]
    [Arguments("metric-nominal")]
    [Arguments("metric-drill-only")]
    [Arguments("metric-fine-first-pitch")]
    [Arguments("metric-nominal-within")]
    [Arguments("metric-nominal-outside")]
    [Arguments("metric-tie")]
    [Arguments("coarse-hundred-shaft")]
    [Arguments("coarse-upper-bound")]
    [Arguments("coarse-above-span")]
    [Arguments("coarse-below-span")]
    [Arguments("unified-drill")]
    [Arguments("unified-past-coarse")]
    [Arguments("taper-nominal-hole")]
    [Arguments("npt-drill")]
    [Arguments("sti-inch-shaft")]
    [Arguments("custom-shaft")]
    [Arguments("zero-diameter")]
    [Arguments("negative-diameter")]
    [Arguments("nan-diameter")]
    [Arguments("infinite-diameter")]
    public async Task Should_select_the_pinned_designation_for_a_measured_face(string key)
    {
        var (row, _) = await SolidCoreReference.ReadRecord("thread_catalogue_fit", "TEDTOOLKIT_THREAD_CATALOGUE_FIT_REFERENCE", key);
        var item = Enum.Parse<ThreadItemRecord>(row.GetProperty("item").GetString()!);
        var side = Enum.Parse<ThreadSideRecord>(row.GetProperty("side").GetString()!);
        var rule = Enum.Parse<ThreadCatalogueFitRuleRecord>(row.GetProperty("rule").GetString()!);
        var recordedDiameter = row.GetProperty("diameter");
        var diameter = recordedDiameter.ValueKind != JsonValueKind.Null ? recordedDiameter.GetDouble()
            : key == "infinite-diameter" ? double.PositiveInfinity : double.NaN;
        var expected = row.GetProperty("result").GetString();

        var found = ThreadCatalogueOperations.TryFit(item, diameter, side, rule, out var designation);

        await Assert.That(found).IsEqualTo(expected is not null);
        await Assert.That(designation).IsEqualTo(expected);
    }

    /// <summary>Uses the same size selection for a shaft under either hole fitting rule.</summary>
    [Test]
    public async Task Should_select_the_same_shaft_size_for_both_rules()
    {
        const ThreadItemRecord item = ThreadItemRecord.IsoMetricCoarse;
        const ThreadSideRecord side = ThreadSideRecord.External;
        await Assert.That(ThreadCatalogueOperations.TryFit(item, 13.5, side, ThreadCatalogueFitRuleRecord.Nominal, out var nominal)).IsTrue();
        await Assert.That(ThreadCatalogueOperations.TryFit(item, 13.5, side, ThreadCatalogueFitRuleRecord.DrillOnly, out var drillOnly)).IsTrue();
        await Assert.That(drillOnly).IsEqualTo(nominal);
    }

    /// <summary>Validates managed enum values in item, side and rule order before attempting a fit.</summary>
    [Test]
    public async Task Should_validate_item_side_and_rule_even_for_an_invalid_diameter()
    {
        const ThreadItemRecord item = ThreadItemRecord.IsoMetricCoarse;
        const ThreadSideRecord side = ThreadSideRecord.External;
        const ThreadItemRecord unknownItem = (ThreadItemRecord)255;
        const ThreadSideRecord unknownSide = (ThreadSideRecord)255;
        const ThreadCatalogueFitRuleRecord unknownRule = (ThreadCatalogueFitRuleRecord)255;
        var badItem = await Assert.That(() => ThreadCatalogueOperations.TryFit(unknownItem, double.NaN, unknownSide, unknownRule, out _))
            .Throws<ArgumentOutOfRangeException>();
        var badSide = await Assert.That(() => ThreadCatalogueOperations.TryFit(item, double.NaN, unknownSide, unknownRule, out _))
            .Throws<ArgumentOutOfRangeException>();
        var badRule = await Assert.That(() => ThreadCatalogueOperations.TryFit(item, double.NaN, side, unknownRule, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(badItem!.ParamName).IsEqualTo("item");
        await Assert.That(badSide!.ParamName).IsEqualTo("side");
        await Assert.That(badRule!.ParamName).IsEqualTo("rule");
    }
}
