namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadEndZoneTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_plan_a_taper_by_height_and_a_round_by_reach(double sagitta)
    {
        var section = await CreateSection(sagitta);
        var span = new WeldBeadSpan(.1, .6);
        var planned = section.TryPlanStraightEndZones(100, span, WeldBeadEnd.Taper, WeldBeadEnd.Round, out var zones);
        await Assert.That(planned).IsTrue();
        await Assert.That(zones.Length).IsEqualTo(3);

        var taper = zones[0].Ramp!.Value;
        var round = zones[2].Ramp!.Value;
        var expectedHeight = 5 / Math.Sqrt(2) + Math.Max(0, sagitta);
        await Assert.That(100 * zones[0].Span.Share).IsEqualTo(expectedHeight).Within(1e-12);
        await Assert.That(100 * zones[2].Span.Share).IsEqualTo(5).Within(1e-12);
        await Assert.That(taper.TipParameter).IsEqualTo(span.StartFraction);
        await Assert.That(round.TipParameter).IsEqualTo(span.EndFraction);
        await Assert.That(taper.GetSectionShare(taper.TipParameter)).IsEqualTo(0);
        await Assert.That(round.GetSectionShare(round.TipParameter)).IsEqualTo(0);
        await Assert.That(zones[1].Span).IsEqualTo(new(taper.FullSectionParameter, round.FullSectionParameter));
        await Assert.That(zones[1].Ramp).IsNull();
    }

    [Test]
    public async Task Should_admit_meeting_rounds_and_refuse_overlapping_end_zones()
    {
        var section = await CreateSection(0);
        var span = new WeldBeadSpan(0, .5);
        var planned = section.TryPlanStraightEndZones(20, span, WeldBeadEnd.Round, WeldBeadEnd.Round, out var zones);
        await Assert.That(planned).IsTrue();
        await Assert.That(zones.Length).IsEqualTo(2);
        await Assert.That(zones[0].Span.EndFraction).IsEqualTo(zones[1].Span.StartFraction);

        var tooShort = section.TryPlanStraightEndZones(19.99, span, WeldBeadEnd.Round, WeldBeadEnd.Round, out var refused);
        await Assert.That(tooShort).IsFalse();
        await Assert.That(refused.IsEmpty).IsTrue();

        var square = section.TryPlanStraightEndZones(19.99, span, WeldBeadEnd.Square, WeldBeadEnd.Square, out var full);
        await Assert.That(square).IsTrue();
        await Assert.That(full.Single()).IsEqualTo(new WeldBeadEndZone(span, null));
    }

    private static async Task<WeldBeadSection> CreateSection(double sagitta)
    {
        var rails = ChamferSize.FromSetbacks(5, 5).MeasureAt(Math.PI / 2);
        var created = WeldBeadSection.TryCreate(rails, sagitta, out var section, out var failure);
        await Assert.That(created).IsTrue().Because(failure.ToString());
        return section!;
    }
}
