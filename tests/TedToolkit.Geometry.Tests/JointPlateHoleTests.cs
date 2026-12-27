// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-frames/src/joint_plate_tests.rs::k_one_line through
// every_member_not_short_has_its_count_on_the_fitted_plate, and measured end limits.

using static TedToolkit.Geometry.JointPlateLayout;

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateHoleTests
{
    private static readonly JointPlateHoleSpec Standard = new(22, 30, 60, 30);
    private static readonly JointPlateHoleSpec Paired = Standard with { Gauge = 55 };

    [Test]
    [Arguments(0d, 0d, 217.5)]
    [Arguments(8d, 15d, 214d)]
    public async Task Should_center_the_chord_and_walk_the_branches_from_their_far_ends(
        double setback, double cutback, double first)
    {
        var members = K();
        var profile = CreateOutline(members, false, setback, cutback).Boundary;
        var positions = PlaceHoles(members, profile, Standard);
        await Assert.That(positions.Length).IsEqualTo(12);
        await Assert.That(positions.Select(h => h.Member).SequenceEqual([0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 2, 2])).IsTrue();
        await Assert.That(positions.All(h => h.Across == 0)).IsTrue();
        await Assert.That(positions.Select(h => h.Along)
            .SequenceEqual([-210d, -150, -90, -30, 30, 90, 150, 210, first, first - 60, first, first - 60])).IsTrue();
        await Assert.That(positions[8].Center.X).IsEqualTo(first / Math.Sqrt(2)).Within(1e-9);
        await Assert.That(positions[8].Center.Y).IsEqualTo(first / Math.Sqrt(2)).Within(1e-9);
        await Assert.That(positions[10].Center.X).IsEqualTo(-first / Math.Sqrt(2)).Within(1e-9);
    }

    [Test]
    public async Task Should_use_the_common_end_on_opposite_lines_and_the_shorter_line_to_set_the_stagger()
    {
        var members = K();
        var boundary = CreateOutline(members).Boundary;
        await CheckPlacement(PlaceHoles(members, boundary, Paired),
            [(1, 190, 27.5), (1, 130, 27.5), (1, 190, -27.5),
             (2, 190, 27.5), (2, 190, -27.5), (2, 130, -27.5)]);
        await CheckPlacement(PlaceHoles(members, boundary, Paired with { Staggered = true }),
            [(0, -180, 27.5), (0, -120, 27.5), (0, -60, 27.5), (0, 0, 27.5),
             (0, 60, 27.5), (0, 120, 27.5), (0, 180, 27.5),
             (1, 212, -27.5), (1, 152, -27.5), (1, 122, 27.5), (1, 182, 27.5),
             (2, 212, 27.5), (2, 152, 27.5), (2, 122, -27.5), (2, 182, -27.5)]);
    }

    [Test]
    public async Task Should_sample_in_the_selected_band_and_follow_the_measured_axis_and_ends()
    {
        var members = K();
        members[0] = members[0] with { Flat = 20 };
        var outline = CreateOutline(members).Boundary;
        await Assert.That(PlaceHoles(members, outline, Standard).Any(h => h.Member == 0)).IsFalse();
        var whole = Standard with { Band = JointPlateHoleBand.Whole };
        await Assert.That(PlaceHoles(members, outline, whole).Count(h => h.Member == 0)).IsEqualTo(8);
        var timber = Paired with { Band = JointPlateHoleBand.WholeLess, SideInset = 22.5 };
        await Assert.That(PlaceHoles(members, outline, timber).Length).IsEqualTo(6);
        await Assert.That(PlaceHoles(members, outline, timber with { SideInset = 22.500001 }).Length).IsEqualTo(0);
        members[0] = members[0] with { Flat = 80, Side = 10 };
        var shifted = PlaceHoles(members, CreateOutline(members).Boundary, Standard with { Pitch = 50 });
        await Assert.That(shifted.Any(h => h.Member == 0)).IsTrue();
        await Assert.That(shifted.Where(h => h.Member == 0).All(h => h.Center.Y == 10 && h.Across == 0)).IsTrue();
        foreach (var i in new[] { 1, 2 })
            await Assert.That(shifted.Where(h => h.Member == i).Select(h => h.Along).SequenceEqual([217.5, 167.5])).IsTrue();

        var tee = Tee(600);
        var plate = CreateOutline(tee).Boundary;
        tee[1] = tee[1] with { Start = 250, End = 410, HasBodyEnds = true };
        var branch = PlaceHoles(tee, plate, Standard).Where(h => h.Member == 1);
        await Assert.That(branch.Select(h => h.Along).SequenceEqual([380d, 320])).IsTrue();
        tee[1] = JointPlateMember.Unmeasured(new(0, 1), 0, 100, 80, false, 1500, 260);
        await Assert.That(PlaceHoles(tee, plate, Standard).All(h => h.Member == 0)).IsTrue();
    }

    [Test]
    public async Task Should_clip_a_through_run_only_when_both_body_ends_are_measured()
    {
        var plate = Polygon([new(-300, -60), new(300, -60), new(300, 60), new(-300, 60)]);
        var tee = Tee(260);
        var unrestricted = PlaceHoles(tee, plate, Standard).Where(h => h.Member == 0);
        await Assert.That(unrestricted.Select(h => h.Along)
            .SequenceEqual([-270d, -210, -150, -90, -30, 30, 90, 150, 210, 270])).IsTrue();
        tee[0] = tee[0] with { Start = -100, End = 95, HasBodyEnds = true };
        var clipped = PlaceHoles(tee, plate, Standard).Where(h => h.Member == 0);
        await Assert.That(clipped.Select(h => h.Along).SequenceEqual([-62.5, -2.5, 57.5])).IsTrue();
    }

    [Test]
    public async Task Should_center_each_arc_run_and_cap_the_count_before_centering()
    {
        var cross = Cross();
        var disk = CreateOutline(cross, true).Boundary;
        var onDisk = PlaceHoles(cross, disk, Standard);
        await Assert.That(onDisk.Length).IsEqualTo(12);
        foreach (var i in new[] { 0, 1 })
            await Assert.That(onDisk.Where(h => h.Member == i).Select(h => h.Along)
                .SequenceEqual([-215d, -155, -95, 95, 155, 215])).IsTrue();

        var tee = Tee(260);
        tee[0] = tee[0] with { Reach = 1500 };
        var capped = PlaceHoles(tee, CreateOutline(tee).Boundary, new(1, 1, 1, 1))
            .Where(h => h.Member == 0).ToArray();
        await Assert.That(capped.Length).IsEqualTo(60);
        await Assert.That(capped[0].Along).IsEqualTo(-29.5);
        await Assert.That(capped[^1].Along).IsEqualTo(29.5);
    }

    [Test]
    [Arguments(60d)]
    [Arguments(90d)]
    public async Task Should_pick_one_phase_per_run_on_either_side_of_a_cross(double pitch)
    {
        var members = Cross();
        var boundary = CreateOutline(members).Boundary;
        var pattern = Paired with { Pitch = pitch, Staggered = true };
        var centers = PlaceHoles(members, boundary, pattern);
        await Assert.That(centers.Any(h => h.Along < 0) && centers.Any(h => h.Along > 0)).IsTrue();
        for (var i = 0; i < centers.Length; i++)
        for (var j = i + 1; j < centers.Length; j++)
        {
            var a = centers[i];
            var b = centers[j];
            if (a.Member != b.Member)
                continue;
            var step = a.Across == b.Across ? pitch : pitch * .5;
            await Assert.That(Math.Abs(a.Along - b.Along)).IsGreaterThanOrEqualTo(step - 1e-9);
        }
    }

    [Test]
    public async Task Should_keep_the_lower_overlap_phase_and_exclude_close_centers_of_the_other_run()
    {
        var boundary = Polygon([new(-300, -60), new(300, -60), new(300, 60), new(20, 60),
            new(20, 10), new(0, 10), new(0, 60), new(-300, 60)]);
        var holes = PlaceHoles(Cross(), boundary, Paired with { Edge = 5, EndClearance = 0, Staggered = true });
        var upper = holes.Where(h => h.Member == 0 && h.Across > 0).Select(h => h.Along).ToArray();
        var lower = holes.Where(h => h.Member == 0 && h.Across < 0).Select(h => h.Along).ToArray();
        await Assert.That(upper.SequenceEqual([-270d, -210, -150, -90, -30, 40, 100, 160, 220, 280])).IsTrue();
        await Assert.That(lower.SequenceEqual([-240d, -180, -120, -60, 0])).IsTrue();
    }

    [Test]
    public async Task Should_recheck_every_center_across_a_notch_narrower_than_the_sampling_step()
    {
        var plate = Polygon([new(-299.75, -60), new(300.25, -60), new(300.25, 60), new(150.4, 60),
            new(150.4, -30), new(150.1, -30), new(150.1, 60), new(-299.75, 60)]);
        var positions = PlaceHoles(Cross(), plate, Standard with { Edge = .05, EndClearance = 0 });
        var chord = positions.Where(h => h.Member == 0).Select(h => h.Along);
        // The grid sees [-299.5,300], but its proposed centre at 150.25 lies in the slot.
        await Assert.That(chord.SequenceEqual([-269.75, -209.75, -149.75, -89.75, -29.75, 30.25, 90.25, 210.25, 270.25])).IsTrue();
        await Assert.That(positions.Any(h => h.Center.X is >= 150.1 and <= 150.4)).IsFalse();
    }

    [Test]
    [Arguments(2, 100, 240)]
    [Arguments(3, 100, 320)]
    [Arguments(4, 105, 400)]
    public async Task Should_fit_the_shortest_grid_reaches_and_recount_the_final_layout(int wanted, int chord, int brace)
    {
        var fit = FitReaches(K(), Standard, [wanted, wanted, wanted], setback: 8, cutback: 15);
        await Assert.That(fit.Reaches.SequenceEqual([(double)chord, brace, brace])).IsTrue();
        await Assert.That(fit.Short.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_distinguish_short_members_from_unachievable_counts_at_the_global_cap()
    {
        var fit = FitReaches(K(), Standard with { Pitch = 1000 }, [4, 4, 4], setback: 8, cutback: 15);
        await Assert.That(fit.Reaches.SequenceEqual([1500d, 1500, 1500])).IsTrue();
        await Assert.That(fit.Short.SequenceEqual([0, 1, 2])).IsTrue();

        var tee = Tee(260);
        var spec = Standard with { Pitch = 50 };
        var trial = FitReaches(tee, spec, [3, 1], setback: 8, cutback: 15);
        await Assert.That(trial.Short.Length).IsEqualTo(0);
        for (var i = 0; i < 2; i++)
            tee[i] = tee[i] with { Reach = trial.Reaches[i] };
        var holes = PlaceHoles(tee, CreateOutline(tee, false, 8, 15).Boundary, spec);
        await Assert.That(holes.Count(h => h.Member == 0) >= 3).IsEqualTo(!trial.Short.Contains(0));
        await Assert.That(holes.Count(h => h.Member == 1) >= 1).IsEqualTo(!trial.Short.Contains(1));

        var shortBody = Tee(260);
        shortBody[1] = shortBody[1] with { Start = 50, End = 169, HasBodyEnds = true };
        var clipped = FitReaches(shortBody, Standard, [0, 3]);
        await Assert.That(clipped.Reaches[1]).IsEqualTo(170d);
        await Assert.That(clipped.Short.SequenceEqual([1])).IsTrue();
    }

    [Test]
    public async Task Should_refuse_invalid_hole_numbers_and_mismatched_counts_before_fitting()
    {
        var members = K();
        var plate = CreateOutline(members).Boundary;
        JointPlateHoleSpec[] invalid =
        [
            Standard with { Pitch = 0 },
            Standard with { Pitch = -1 },
            Standard with { Pitch = double.NaN },
            Standard with { Diameter = double.NaN },
            Standard with { Edge = double.PositiveInfinity },
            Standard with { Gauge = 0, Staggered = true },
            Standard with { Pitch = double.Epsilon },
            Standard with { Pitch = 10 },
            Standard with { Diameter = .5 },
            Standard with { EndClearance = -1 },
            Standard with { Band = JointPlateHoleBand.WholeLess, SideInset = -1 },
        ];
        foreach (var spec in invalid)
            await Assert.That(() => PlaceHoles(members, plate, spec)).Throws<ArgumentException>();
        await Assert.That(() => FitReaches(members, Standard, [2, 2])).Throws<ArgumentException>();
        await Assert.That(() => FitReaches(members, Standard, [2, 2, 2, 2])).Throws<ArgumentException>();
        await Assert.That(() => FitReaches(members, Standard, [2, 61, 2])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FitReaches(members, Standard, [2, -1, 2])).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CheckPlacement(JointPlateHole[] holes, (int Member, double Along, double Across)[] expected)
    {
        await Assert.That(holes.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < holes.Length; i++)
        {
            await Assert.That(holes[i].Member).IsEqualTo(expected[i].Member);
            await Assert.That(holes[i].Along).IsEqualTo(expected[i].Along).Within(1e-3);
            await Assert.That(holes[i].Across).IsEqualTo(expected[i].Across).Within(1e-3);
        }
    }

    private static JointPlateMember[] K()
    {
        var t = Math.Sqrt(.5);
        return [Member(new(1, 0), true), Member(new(t, t), false), Member(new(-t, t), false)];
    }

    private static JointPlateMember[] Tee(double reach) =>
        [Member(new(1, 0), true) with { Reach = reach }, Member(new(0, 1), false) with { Reach = reach }];

    private static JointPlateMember[] Cross() => [Member(new(1, 0), true), Member(new(0, 1), true)];

    private static JointPlateMember Member(Vector2d axis, bool through) =>
        JointPlateMember.Unmeasured(axis, 0, 100, 80, through, 0, 260);

    private static PlanarProfileLoop Polygon(Point2d[] points) => new([.. points.Select((p, i) =>
        new ProfileLine(p, points[(i + 1) % points.Length]))]);
}
