using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SheetRipLapTests
{
    [Test]
    public async Task Should_match_pinned_miter_and_fixed_cutbacks_from_portable_rules()
    {
        var miter = new SheetRipLap.Miter(.5);
        (SheetRipLap Lap, double Turn, double Thickness)[] cases =
        [
            (miter, Math.PI / 2, 2), (miter, -Math.PI / 2, 2), (miter, 0, 2),
            (miter, Math.PI, 2), (miter, -Math.PI, 2), (miter, Math.PI / 6, 1.5),
            (miter, 1e-12, 2), (new SheetRipLap.Miter(0), Math.PI / 2, 2),
            (new SheetRipLap.Fixed(.4, 1.2), Math.PI / 2, 2), (new SheetRipLap.Fixed(-1, 2), -Math.PI / 6, 1),
        ];
        var observations = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        var expected = observations["sheet-rip-lap"];
        await Assert.That(expected.Length).IsEqualTo(cases.Length * 2);
        for (var i = 0; i < cases.Length; i++)
        {
            var (lap, turn, thickness) = cases[i];
            var portable = JsonSerializer.Deserialize<SheetRipLapRecord>(JsonSerializer.Serialize(SheetLayoutConverter.ToRecord(lap)))
                ?? throw new InvalidOperationException("The lap rule did not round trip.");
            await Assert.That(SheetLayoutConverter.ToKernel(portable)).IsEqualTo(lap);
            var (first, second) = SheetDevelopmentOperations.GetRipCutbacks(portable, turn, thickness);
            await Assert.That(first).IsEqualTo(expected[2 * i]).Within(1e-12).Because($"first cutback of case {i}");
            await Assert.That(second).IsEqualTo(expected[2 * i + 1]).Within(1e-12).Because($"second cutback of case {i}");
        }
    }

    [Test]
    [Arguments(Math.PI / 2, 2.353553390593274)]
    [Arguments(-Math.PI / 2, .3535533905932738)]
    [Arguments(0d, .25)]
    public async Task Should_leave_half_the_gap_at_the_material_side_of_each_panel(double turn, double cutback)
    {
        var (first, second) = new SheetRipLap.Miter(.5).GetCutbacks(turn, 2);
        await Assert.That(first).IsEqualTo(cutback).Within(1e-12);
        await Assert.That(second).IsEqualTo(cutback).Within(1e-12);
    }
}
