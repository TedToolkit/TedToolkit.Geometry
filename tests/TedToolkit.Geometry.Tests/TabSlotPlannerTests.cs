namespace TedToolkit.Geometry.Tests;

internal sealed class TabSlotPlannerTests
{
    private static readonly double LaserGap = TabSlotPlanner.GetMinimumLaserGap(.1, .5);

    [Test]
    public async Task Should_place_count_automatic_and_pitch_layouts_on_the_pinned_fixture()
    {
        var stretch = new ParameterInterval(20, 140);
        await Assert.That(LaserGap).IsEqualTo(.7);
        await CheckStarts(TabSlotPlanner.Plan(stretch, new TabSlotLayout.FixedCount(3), 20, 10, LaserGap), [30, 70, 110]);
        await CheckStarts(TabSlotPlanner.Plan(stretch, new TabSlotLayout.FixedCount(1), 20, 10, LaserGap), [70]);
        await CheckStarts(TabSlotPlanner.Plan(stretch, new TabSlotLayout.Automatic(), 18, 18, LaserGap), [38, 104]);
        await CheckStarts(TabSlotPlanner.Plan(stretch, new TabSlotLayout.FixedPitch(35), 20, 10, LaserGap), [35, 70, 105]);
        var split = new TabSlotLayout.FixedCount(2);
        await CheckStarts(TabSlotPlanner.Plan(new(20, 70), split, 10, 5, LaserGap), [25, 55]);
        await CheckStarts(TabSlotPlanner.Plan(new(90, 140), split, 10, 5, LaserGap), [95, 125]);
    }

    [Test]
    public async Task Should_respect_the_last_tab_and_report_the_geometric_reason_for_an_empty_stretch()
    {
        var exactPitch = TabSlotPlanner.Plan(new(0, .3 + .05), new TabSlotLayout.FixedPitch(.1), .05, 0, 0);
        await CheckStarts(exactPitch, [0, .1, .2, .3]);
        var longStretch = TabSlotPlanner.Plan(new(0, 3000), new TabSlotLayout.FixedCount(250), 10, 5, LaserGap);
        await Assert.That(longStretch.Tabs.Length).IsEqualTo(250);
        await Assert.That(longStretch.Tabs[^1].End).IsEqualTo(2995).Within(1e-9);

        var stretch = new ParameterInterval(20, 140);
        var tooShort = (TabStretchSkip.TooShort)TabSlotPlanner.Plan(stretch, new TabSlotLayout.FixedCount(6), 20, 10, LaserGap).Skip!;
        await Assert.That(tooShort.MostTabs).IsEqualTo(4L);
        await Assert.That(tooShort.Length).IsEqualTo(120);
        await Assert.That(tooShort.RequiredLength).IsEqualTo(143.5).Within(1e-12);
        var smallPitch = (TabStretchSkip.PitchTooSmall)TabSlotPlanner.Plan(stretch, new TabSlotLayout.FixedPitch(20.6999), 20, 10,
            LaserGap).Skip!;
        await Assert.That(smallPitch.Gap).IsEqualTo(.6999).Within(1e-9);
        await Assert.That(smallPitch.MinimumGap).IsEqualTo(LaserGap);
        await Assert.That(() => TabSlotPlanner.Plan(new(0, 1e12), new TabSlotLayout.Automatic(), 1, 0, 0))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TabSlotPlanner.Plan(new(0, 1), new TabSlotLayout.FixedCount(0), 1, 0, 0))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_keep_seeded_widths_deterministic_inside_their_usable_stretches()
    {
        var fixedCount = new TabSlotLayout.FixedCount(4);
        var tabs = TabSlotPlanner.Plan(new(0, 100), fixedCount, 6, 5, LaserGap, widthVariation: 2, seed: 11).Tabs;
        double[] expectedWidths = [5.264977571683633, 6.281229361676283, 4.990084805651991, 6.479223687500724];
        for (var i = 0; i < expectedWidths.Length; i++)
            await Assert.That(tabs[i].Width).IsEqualTo(expectedWidths[i]).Within(1e-14);
        await Assert.That(TabSlotPlanner.GetStretchSeed(5, 0)).IsEqualTo(0x9C11113D85A25F8AUL);
        await Assert.That(TabSlotPlanner.GetStretchSeed(5, 1)).IsEqualTo(0x5286C2010EF9D846UL);

        TabSlotLayout[] layouts = [new TabSlotLayout.FixedCount(1), fixedCount, new TabSlotLayout.Automatic(),
            new TabSlotLayout.FixedPitch(12)];
        foreach (var layout in layouts)
        for (ulong seed = 0; seed < 200; seed++)
        {
            var plan = TabSlotPlanner.Plan(new(10, 110), layout, 6, 5, LaserGap, widthVariation: 50, seed: seed);
            var placed = plan.Tabs.ToArray();
            await Assert.That(placed[0].Start).IsGreaterThanOrEqualTo(15 - 1e-9);
            await Assert.That(placed[^1].End).IsLessThanOrEqualTo(105 + 1e-9);
            await Assert.That(placed.All(tab => tab.Width >= .6 - 1e-9)).IsTrue();
            for (var i = 1; i < placed.Length; i++)
                await Assert.That(placed[i].Start - placed[i - 1].End).IsGreaterThanOrEqualTo(LaserGap - 1e-9);
        }
    }

    [Test]
    public async Task Should_return_closed_tab_and_slot_profiles_with_chamfers_only_on_the_free_tip()
    {
        var tab = new TabPlacement(30, 20);
        await Assert.That(TabSlotPlanner.TryCreateTabOutline(tab, 6, 0, out var rectangle)).IsTrue();
        await Assert.That(rectangle!.Outer.GetSignedArea().Value).IsEqualTo(120).Within(1e-9);
        await Assert.That(TabSlotPlanner.TryCreateTabOutline(tab, 6, 0, out var chamfered, tipChamfer: 2)).IsTrue();
        await Assert.That(chamfered!.Outer.Segments.Length).IsEqualTo(6);
        await Assert.That(chamfered.Outer.IsClosed(0)).IsTrue();
        await Assert.That(chamfered.Outer.GetSignedArea().Value).IsEqualTo(116).Within(1e-9);

        var squareSlot = TabSlotPlanner.CreateSlotOutline(tab, new(30, 36), .1);
        await Assert.That(squareSlot.Outer.Segments.Length).IsEqualTo(4);
        await Assert.That(squareSlot.Outer.GetSignedArea().Value).IsEqualTo(125.24).Within(1e-9);
        var turned = TabSlotPlanner.CreateSlotOutline(tab, new(30, 36), .1, .25, new(0, 1));
        await Assert.That(turned.Outer.GetSignedArea().Value).IsEqualTo(20.2 * 6.5).Within(1e-9);
        await Assert.That(turned.Outer.Segments[0].Start).IsEqualTo(new Point2d(-29.75, 29.9));
        await Assert.That(TabSlotPlanner.TryCreateTabOutline(tab, -1, 0, out _)).IsFalse();
        await Assert.That(() => TabSlotPlanner.TryCreateTabOutline(tab, 6, 0, out _, tipChamfer: 6))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TabSlotPlanner.CreateSlotOutline(tab, new(30, 36), .1, direction: new(0, 2)))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CheckStarts(TabStretchPlan plan, double[] expected)
    {
        await Assert.That(plan.Skip).IsNull();
        await Assert.That(plan.Tabs.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(plan.Tabs[i].Start).IsEqualTo(expected[i]).Within(1e-9);
    }
}
