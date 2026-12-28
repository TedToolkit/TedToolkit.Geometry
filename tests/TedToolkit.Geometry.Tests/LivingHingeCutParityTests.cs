// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays doc/src/living_hinge_tests.rs and engine/tests/unit/cmd/living_hinge_tests.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class LivingHingeCutParityTests
{
    private static readonly Frame3d Top = Frame3d.Identity.Translate(new(0, 0, 3));
    private static readonly PlanarProfileLoop Band = Rectangle(40, 0, 80, 80);

    [Test]
    public async Task Should_remove_the_ninety_five_slots_of_the_agent_example()
    {
        // engine/tests/unit/cmd/living_hinge_tests.rs::the_agent_example_cuts_what_the_design_says.
        var wall = BrepPrimitives.CreateBox(Frame3d.Identity, 120, 80, 3);
        var cut = LivingHingeCut.Create([wall], Top, [Band], angleRadians: Math.PI / 2);
        var plan = cut.Plan;
        await Assert.That(plan.Slots.Length).IsEqualTo(95);
        await Assert.That(plan.Rows).IsEqualTo(27);
        await Assert.That(plan.Slots.Count(s => s.Kind == HingeSlotKind.Whole)).IsEqualTo(67);
        await Assert.That(plan.Slots.Count(s => s.Kind == HingeSlotKind.Shortened)).IsEqualTo(0);
        await Assert.That(plan.Slots.Count(s => s.Kind == HingeSlotKind.RunOut)).IsEqualTo(28);
        await Assert.That(plan.LeftOut).IsEqualTo(26);
        await Assert.That(plan.BandWidth).IsEqualTo(40d).Within(1e-9);
        await Assert.That(plan.OpenArea).IsEqualTo(354.104690).Within(1e-5);
        await Assert.That(cut.Tool.GetMaterialCensus()).IsEqualTo((95, 0));
        await Assert.That(cut.Reach).IsEqualTo(4.06).Within(1e-10);
        await Assert.That(cut.ShortSlots).IsFalse();
        await Assert.That(cut.SlowCut).IsFalse();
        await Assert.That(cut.SuppressedRunOuts).IsEqualTo(0);
        await Assert.That(cut.PlatesWithOtherFaces.IsEmpty).IsTrue();

        // Read the actual tool caps in sketch coordinates. Both solids are
        // uniform through Z, so their planar difference extrudes exactly over
        // the plate thickness. The 28 run-outs extend beyond the stock.
        var stock = wall.ReadLivingHingePlate(Top);
        var apertures = cut.Tool.ReadLivingHingePlate(Top);
        await Assert.That(apertures.Regions.Length).IsEqualTo(95);
        var kept = PlanarProfileBoolean.Combine(stock.Regions.AsSpan(), apertures.Regions.AsSpan(),
            PlanarBooleanOperation.Difference, 1e-7);
        await Assert.That(kept.Single().Holes.Length).IsEqualTo(67);
        var result = cut.CutThroughPrism(wall);
        var machined = result.ReadLivingHingePlate(Top);
        await Assert.That(machined.Regions.Single().Holes.Length).IsEqualTo(67);
        await Assert.That(machined.Regions.Single().GetSignedArea().Value)
            .IsEqualTo(kept.Single().GetSignedArea().Value).Within(1e-5);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        var after = result.GetVolume(1e-8);
        await Assert.That(after).IsEqualTo(27737.685930).Within(1e-5);
        await Assert.That(wall.GetVolume() - after).IsEqualTo(3 * plan.OpenArea).Within(1e-3);
    }

    [Test]
    [Arguments(0)]
    [Arguments(90)]
    public async Task Should_cut_the_translated_plate_in_both_sketch_directions(int degrees)
    {
        // doc/src/living_hinge_tests.rs::a_living_hinge_cuts_its_slots_through_the_plate.
        var plate = Plate(-3);
        var field = degrees == 0 ? Rectangle(30, 20, 70, 40) : Rectangle(40, 10, 60, 50);
        var cut = LivingHingeCut.Create([plate], Frame3d.Identity, [field], new(10, 3, 2), degrees * Math.PI / 180);
        var plan = cut.Plan;
        await Assert.That(plan.Rows).IsGreaterThan(0);
        await Assert.That(plan.Rows).IsLessThanOrEqualTo(plan.Slots.Length);
        await Assert.That(plan.OutlineLength).IsGreaterThan(plan.CutLength);
        await Assert.That(plan.CutLength).IsGreaterThan(0d);
        await Assert.That(plan.BandWidth).IsEqualTo(20d).Within(1e-9);
        await Assert.That(plan.Slots.All(s => s.Kind != HingeSlotKind.RunOut)).IsTrue();
        await Assert.That(cut.Tool.GetMaterialCensus()).IsEqualTo((plan.Slots.Length, 0));
        await Assert.That(cut.Tool.GetVolume(1e-8)).IsEqualTo(2 * cut.Reach * plan.OpenArea).Within(1e-5);
        var bounds = cut.Tool.GetBounds(BrepBoundsMode.Tight);
        await Assert.That(bounds.Min.Z).IsEqualTo(-cut.Reach).Within(1e-9);
        await Assert.That(bounds.Max.Z).IsEqualTo(cut.Reach).Within(1e-9);
        var body = cut.CutThroughPrism(plate);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var removed = 18000 - body.GetVolume(1e-8);
        await Assert.That(removed).IsGreaterThan(20d);
        await Assert.That(removed).IsLessThan(240d + 1e-6);
        await Assert.That(removed).IsEqualTo(3 * plan.OpenArea).Within(1e-3);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_unite_the_stack_or_the_two_separate_plates_before_counting_slots(bool stacked)
    {
        var first = Plate(-3);
        var second = stacked ? Plate(-6) : Plate(0).Translate(new(200, 0, 0));
        var field = Rectangle(30, 20, 70, 40);
        var one = LivingHingeCut.Create([first], Frame3d.Identity, [field], new(10, 3, 2));
        var both = LivingHingeCut.Create([first, second], Frame3d.Identity, [field], new(10, 3, 2));
        await Assert.That(one.Plan.Slots.Length).IsGreaterThan(0);
        await Assert.That(both.Plan.Slots.SequenceEqual(one.Plan.Slots)).IsTrue();
        await Assert.That(both.Tool.GetMaterialCensus()).IsEqualTo((one.Plan.Slots.Length, 0));
        await Assert.That(both.Reach).IsEqualTo((stacked ? 6 : 3) * 1.02 + 1).Within(1e-9);
    }

    [Test]
    public async Task Should_replan_to_count_stopped_edges_and_warn_when_the_rows_cannot_overlap()
    {
        var wall = BrepPrimitives.CreateBox(Frame3d.Identity, 120, 80, 3);
        var clipped = LivingHingeCut.Create([wall], Top, [Band], new(Clip: HingeClip.Whole), Math.PI / 2);
        await Assert.That(clipped.SuppressedRunOuts).IsEqualTo(28);
        await Assert.That(clipped.Plan.Slots.All(s => s.Kind == HingeSlotKind.Whole)).IsTrue();
        var inset = LivingHingeCut.Create([wall], Top, [Rectangle(40, 10, 80, 70)],
            new(10, 12, 3, Clip: HingeClip.Whole), Math.PI / 2);
        await Assert.That(inset.SuppressedRunOuts).IsEqualTo(0);
        await Assert.That(inset.ShortSlots).IsTrue();
    }

    [Test]
    public async Task Should_reject_missing_targets_empty_cuts_and_over_budget_tools_before_extruding()
    {
        var plate = Plate(-3);
        await Assert.That(() => LivingHingeCut.Create([], Frame3d.Identity, [Band])).Throws<ArgumentException>();
        await Assert.That(() => LivingHingeCut.Create([plate], Frame3d.Identity, [Rectangle(200, 0, 240, 20)], new(10, 3, 2)))
            .Throws<InvalidOperationException>();
        var dense = Rectangle(10, 10, 90, 50);
        var spec = new LivingHingeSpec(2, 1, .5);
        await Assert.That(LivingHingePattern.Plan([dense], [Rectangle(0, 0, 100, 60)], spec).Slots.Length)
            .IsGreaterThan(500);
        await Assert.That(() => LivingHingeCut.Create([plate], Frame3d.Identity, [dense], spec))
            .Throws<InvalidOperationException>();
        await Assert.That(() => LivingHingeCut.Create([plate], Frame3d.Identity.Translate(new(0, 0, 1e7)), [dense]))
            .Throws<InvalidOperationException>();
        await Assert.That(() => LivingHingeCut.Create([plate], Frame3d.Identity, [dense], cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_reject_a_blind_cut_and_a_pocket_floor_before_projecting_the_stock()
    {
        var stock = Plate(-3);
        var cut = LivingHingeCut.Create([stock], Frame3d.Identity, [Rectangle(30, 20, 70, 40)], new(10, 3, 2));
        await Assert.That(() => cut.CutThroughPrism(Plate(-6))).Throws<NotSupportedException>();
        var recess = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(35, 20, -1)), 20, 10, 2);
        var pocket = Brep.Boolean(stock, recess, BrepBooleanOperation.Difference);
        await Assert.That(() => cut.CutThroughPrism(pocket)).Throws<NotSupportedException>();
        await Assert.That(() => cut.CutThroughPrism(stock, new(true))).Throws<OperationCanceledException>();
    }

    private static Brep Plate(double z) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, 0, z)), 100, 60, 3);

    private static PlanarProfileLoop Rectangle(double x0, double y0, double x1, double y1) =>
        new([new ProfileLine(new(x0, y0), new(x1, y0)), new ProfileLine(new(x1, y0), new(x1, y1)),
            new ProfileLine(new(x1, y1), new(x0, y1)), new ProfileLine(new(x0, y1), new(x0, y0))]);
}
