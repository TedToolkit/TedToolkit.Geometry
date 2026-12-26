// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCraft feature-cell-grid/src/living_hinge/tests.rs, with hand-computed millimeter witnesses.

namespace TedToolkit.Geometry.Tests;

internal sealed class LivingHingePatternParityTests
{
    private static readonly PlanarProfileLoop Band = Rectangle(0, 30, 60, 70);
    private static readonly PlanarProfileLoop Plate = Rectangle(0, 0, 60, 100);

    [Test]
    [Arguments(HingeClip.RunOut, 3d, 0d, 27, 95, 41, 26, 28, 0, 1366d)]
    [Arguments(HingeClip.Shorten, 3d, 0d, 27, 95, 41, 54, 0, 0, 1326.8)]
    [Arguments(HingeClip.Whole, 3d, 0d, 27, 41, 41, 0, 0, 54, 811.8)]
    [Arguments(HingeClip.RunOut, 5d, 0d, 27, 67, 41, 0, 26, 28, 1199.2)]
    [Arguments(HingeClip.RunOut, 3d, 2d, 24, 72, 48, 0, 24, 6, 1218d)]
    public async Task Should_match_the_staggered_band_and_material_report(HingeClip clip, double bridge, double margin,
        int rows, int total, int whole, int shortened, int runOut, int omitted, double length)
    {
        var plan = LivingHingePattern.Plan([Band], [Plate], new(Bridge: bridge, Margin: margin, Clip: clip));
        await Assert.That(plan.Rows).IsEqualTo(rows);
        await Assert.That(plan.BandWidth).IsEqualTo(40d);
        await Assert.That(plan.Slots.Length).IsEqualTo(total);
        await Assert.That(plan.LeftOut).IsEqualTo(omitted);
        await Assert.That(plan.Slots.Count(s => s.Kind == HingeSlotKind.Whole)).IsEqualTo(whole);
        await Assert.That(plan.Slots.Count(s => s.Kind == HingeSlotKind.Shortened)).IsEqualTo(shortened);
        await Assert.That(plan.Slots.Count(s => s.Kind == HingeSlotKind.RunOut)).IsEqualTo(runOut);
        await Assert.That(plan.CutLength).IsEqualTo(length).Within(1e-9);
        var caps = whole + shortened + runOut / 2d;
        await Assert.That(plan.OpenArea).IsEqualTo(length * .2 + Math.PI * .01 * caps).Within(1e-9);
        await Assert.That(plan.OutlineLength).IsEqualTo(length * 2 + Math.PI * .2 * caps).Within(1e-9);
    }

    [Test]
    public async Task Should_keep_the_two_staggered_phases_in_index_order()
    {
        var plan = LivingHingePattern.Plan([Band], [Plate]);
        var ends = plan.Slots.Where(s => s.Row == 0).ToArray();
        await Assert.That(ends.Select(s => s.Index).SequenceEqual([5L, 6L, 7L, 8L])).IsTrue();
        await Assert.That(ends[0].V).IsEqualTo(30.5);
        await Assert.That(ends[0].Crossing).IsEqualTo((double?)0);
        await Assert.That(ends[3].Crossing).IsEqualTo((double?)60);
        await CheckEnds(ends, [(-1.4, 5.4), (8.6, 28.4), (31.6, 51.4), (54.6, 61.4)]);
        var middle = plan.Slots.Where(s => s.Row == 13).ToArray();
        await Assert.That(middle[0].V).IsEqualTo(50d);
        await CheckEnds(middle, [(1.4, 16.9), (20.1, 39.9), (43.1, 58.6)]);
        await CheckEnds(plan.Slots.Where(s => s.Row == 26).ToArray(), [(-1.4, 5.4), (8.6, 28.4), (31.6, 51.4), (54.6, 61.4)]);
    }

    [Test]
    public async Task Should_run_into_the_bore_and_stop_at_its_corner_discs()
    {
        var plan = LivingHingePattern.Plan([Band], [Plate, Rectangle(20, 46.5, 40, 53.5)]);
        await Assert.That(plan.Slots.Length).IsEqualTo(92);
        var corner = Math.Sqrt(1.4 * 1.4 - 1);
        foreach (var row in new[] { 12, 14 })
        {
            var pieces = Middle(row);
            await CheckEnds(pieces, [(8.6, 21.4), (38.6, 51.4)]);
            await Assert.That(pieces.All(s => s.Kind == HingeSlotKind.RunOut)).IsTrue();
        }
        foreach (var row in new[] { 10, 16 })
        {
            var pieces = Middle(row);
            await CheckEnds(pieces, [(8.6, 20 - corner), (40 + corner, 51.4)]);
            await Assert.That(pieces.All(s => s.Kind == HingeSlotKind.Shortened)).IsTrue();
        }
        foreach (var row in new[] { 11, 13, 15 })
            await Assert.That(Middle(row)).IsEmpty();

        LivingHingeSlot[] Middle(int row) => plan.Slots.Where(s => s.Row == row && s.Start > 8 && s.End < 52).ToArray();
    }

    [Test]
    public async Task Should_share_a_lattice_slot_across_a_hole_and_shorten_a_split_near_closed_material()
    {
        var field = Rectangle(0, 0, 60, 3);
        var plate = Rectangle(0, -10, 60, 15);
        var hole = Rectangle(30, -1, 36, 6);
        var through = LivingHingePattern.Plan([field], [plate, hole], anchor: new(33, 1.5));
        await CheckEnds(through.Slots.ToArray(), [(1.4, 19.9), (23.1, 42.9), (46.1, 61.4)]);
        await Assert.That(through.Slots[1].Kind).IsEqualTo(HingeSlotKind.Whole);

        var split = LivingHingePattern.Plan([Band, Rectangle(25, 45, 35, 55)], [Plate]);
        await Assert.That(split.Slots.Length).IsEqualTo(98);
        await CheckEnds(split.Slots.Where(s => s.Row == 13 && s.Index == 0).ToArray(), [(20.1, 24.9), (35.1, 39.9)]);
    }

    [Test]
    [Arguments(30d)]
    [Arguments(-30d)]
    [Arguments(90d)]
    [Arguments(120d)]
    public async Task Should_keep_the_pattern_when_the_field_plate_and_angle_turn_together(double degrees)
    {
        var theta = degrees * Math.PI / 180;
        var field = Rectangle(0, 30, 60, 70, theta);
        var plate = Rectangle(0, 0, 60, 100, theta);
        var actual = LivingHingePattern.Plan([field], [plate], angleRadians: theta);
        var expected = LivingHingePattern.Plan([Band], [Plate]);
        await Assert.That(actual.Rows).IsEqualTo(27);
        await Assert.That(actual.Slots.Length).IsEqualTo(95);
        for (var i = 0; i < expected.Slots.Length; i++)
        {
            var (a, b) = (actual.Slots[i], expected.Slots[i]);
            await Assert.That(a.Row).IsEqualTo(b.Row);
            await Assert.That(a.Kind).IsEqualTo(b.Kind);
            await Assert.That(a.Start).IsEqualTo(b.Start).Within(1e-9);
            await Assert.That(a.End).IsEqualTo(b.End).Within(1e-9);
        }
    }

    // cad-geom/src/plane_geom.rs::a_turned_plane_keeps_its_origin_and_normal_and_turns_x_towards_y.
    [Test]
    public async Task Should_preserve_the_translated_plane_while_turning_its_placement_axes()
    {
        var frame = Frame3d.Identity.Translate(new(1, 2, 3));
        var quarter = LivingHingePattern.TurnFrame(frame, Math.PI / 2);
        await Assert.That(quarter.Origin).IsEqualTo(frame.Origin);
        await Assert.That(quarter.XAxis.Subtract(new(0, 1, 0)).Length).IsLessThan(1e-12);
        await Assert.That(quarter.YAxis.Subtract(new(-1, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(quarter.ZAxis.Subtract(new(0, 0, 1)).Length).IsLessThan(1e-12);
        var p = quarter.ToLocal(new Point3d(1, 3, 3));
        await Assert.That(p.OffsetFrom(new(1, 0, 0)).Length).IsLessThan(1e-12);
        var third = LivingHingePattern.TurnFrame(frame, Math.PI / 6);
        var h = Math.Sqrt(3) / 2;
        await Assert.That(third.XAxis.Subtract(new(h, .5, 0)).Length).IsLessThan(1e-12);
        await Assert.That(third.YAxis.Subtract(new(-.5, h, 0)).Length).IsLessThan(1e-12);
        await Assert.That(third.ZAxis.Subtract(new(0, 0, 1)).Length).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(4d, -1.4, 8.6)]
    [Arguments(6d, 1.4, 11.4)]
    [Arguments(5d, -1.4, 8.6)]
    public async Task Should_choose_the_nearer_air_end_and_break_a_tie_to_the_left(double center, double start, double end)
    {
        var plate = Rectangle(0, -15, 10, 15);
        var plan = LivingHingePattern.Plan([Rectangle(-30, 0, 90, 3)], [plate], anchor: new(center, 1.5));
        await CheckEnds(plan.Slots.ToArray(), [(start, end)]);
        await Assert.That(plan.Slots[0].Kind).IsEqualTo(HingeSlotKind.RunOut);
    }

    [Test]
    public async Task Should_cut_a_closed_counterclockwise_stadium_in_the_hinge_frame()
    {
        var region = new LivingHingeSlot(0, 0, 5, 0, 10, HingeSlotKind.Whole, null).ToRegion(.2);
        await Assert.That(region.Holes.IsEmpty).IsTrue();
        await Assert.That(region.Outer.Segments.Length).IsEqualTo(4);
        await Assert.That(region.Outer.IsClosed(1e-12)).IsTrue();
        await Assert.That(region.GetSignedArea().Value).IsEqualTo(2 + Math.PI * .01).Within(1e-12);
    }

    [Test]
    public async Task Should_distinguish_material_overlap_from_touches_and_holes()
    {
        var plate = Rectangle(0, 0, 120, 80);
        var hole = Rectangle(20, 20, 40, 40);
        var disc = new PlanarProfileLoop([new ProfileArc(new(130, 40), 10, 0, Math.Tau)]);
        await Assert.That(LivingHingePattern.MeetsPlate([Rectangle(40, 0, 80, 80)], [plate])).IsTrue();
        await Assert.That(LivingHingePattern.MeetsPlate([Rectangle(120, 0, 160, 80)], [plate])).IsFalse();
        await Assert.That(LivingHingePattern.MeetsPlate([Rectangle(120, 80, 140, 100)], [plate])).IsFalse();
        await Assert.That(LivingHingePattern.MeetsPlate([disc], [plate])).IsFalse();
        await Assert.That(LivingHingePattern.MeetsPlate([hole], [plate, hole])).IsFalse();
        await Assert.That(LivingHingePattern.MeetsPlate([Rectangle(25, 25, 35, 35)], [plate, hole])).IsFalse();
        await Assert.That(LivingHingePattern.MeetsPlate([Rectangle(10, 10, 50, 50)], [plate, hole])).IsTrue();
    }

    [Test]
    public async Task Should_refuse_bad_dimensions_and_the_first_oversized_lattice()
    {
        await Assert.That(() => LivingHingePattern.Plan([], [Plate])).Throws<ArgumentException>();
        await Assert.That(() => LivingHingePattern.Plan([Band], [])).Throws<ArgumentException>();
        await Assert.That(() => LivingHingePattern.Plan([Band], [Plate], new(RowSpacing: .2))).Throws<ArgumentException>();
        await Assert.That(() => LivingHingePattern.Plan([Band], [Plate], new(SlotLength: double.NaN))).Throws<ArgumentException>();
        await Assert.That(() => LivingHingePattern.Plan([Band], [Plate], new(Margin: -1))).Throws<ArgumentException>();
        await Assert.That(() => LivingHingePattern.Plan([Band], [Plate], anchor: new(double.NaN, 0))).Throws<ArgumentOutOfRangeException>();
        var huge = Rectangle(-1e6, -1e6, 1e6, 1e6);
        await Assert.That(() => LivingHingePattern.Plan([huge], [Plate])).Throws<InvalidOperationException>();
        await Assert.That(() => LivingHingePattern.Plan([Band], [Plate], cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task CheckEnds(LivingHingeSlot[] slots, (double A, double B)[] expected)
    {
        await Assert.That(slots.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < slots.Length; i++)
        {
            await Assert.That(slots[i].Start).IsEqualTo(expected[i].A).Within(1e-9);
            await Assert.That(slots[i].End).IsEqualTo(expected[i].B).Within(1e-9);
        }
    }

    private static PlanarProfileLoop Rectangle(double x0, double y0, double x1, double y1, double angle = 0)
    {
        var points = new[] { Turn(x0, y0), Turn(x1, y0), Turn(x1, y1), Turn(x0, y1) };
        return new([.. points.Select((p, i) => new ProfileLine(p, points[(i + 1) % points.Length]))]);

        Point2d Turn(double x, double y)
        {
            var (sin, cos) = Math.SinCos(angle);
            return new(x * cos - y * sin, y * cos + x * sin);
        }
    }
}
