// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-frames/tests/frame_joint_plate.rs::packers_lose_the_hole_circles
// through a_short_branch_packer_stops_at_its_end via the public joint recipe.

using static TedToolkit.Geometry.JointPlateLayout;

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateDrilledTests
{
    private static readonly JointPlateHoleSpec Pattern = new(22, 30, 60, 30);
    private static readonly JointPlateSettings Drilled = new(10, Holes: Pattern);
    private const double HoleArea = Math.PI * 11 * 11;

    [Test]
    public async Task Should_subtract_only_the_two_brace_holes_from_each_packer_and_preserve_its_outline()
    {
        var joint = K();
        var measured = Members(-90, -10);
        var plate = CreateLayout(joint, measured, Drilled);
        await Assert.That(plate.Packers.Select(p => p.Member).SequenceEqual([1, 2])).IsTrue();
        await Assert.That(plate.FarPackers.Length).IsEqualTo(0);
        await Assert.That(plate.Plates.Length).IsEqualTo(1);
        await Assert.That(plate.Bare.Length).IsEqualTo(0);
        var top = plate.Plates[0].Region;
        var centers = await Centers(top, 12);
        var a = 260 / Math.Sqrt(2);
        await Area(top, (260 + a) * (a + 50) - 12 * HoleArea);

        // In the right brace's along/across frame, the chord excludes s+t <= 50√2.
        // The top clips at s+t=260 on t>=0; the oblique right edge on t<0
        // has slope ds/dt=(260√2-210)/310. The equal-gap tie awards the
        // triangle shared by both braces to the lower member index.
        var cut = 50 * Math.Sqrt(2);
        var slope = (260 * Math.Sqrt(2) - 210) / 310;
        var first = 100 * (260 - cut) - 1250 * (1 + slope);
        var overlap = .5 * (100 - cut) * (100 - cut);
        foreach (var (member, slab) in plate.Packers)
        {
            await CheckSlab(slab, 0, -10, 0);
            var body = slab.Region;
            var bores = await Centers(body, 2);
            var blank = member == 1 ? first : first - overlap;
            await Assert.That(body.Outer.GetSignedArea().Value).IsEqualTo(blank).Within(1e-3);
            await Area(body, blank - 2 * HoleArea);
            foreach (var station in new[] { 217.5, 157.5 })
            {
                var y = station / Math.Sqrt(2);
                var expected = new Point2d(member == 1 ? y : -y, y);
                await Assert.That(bores.Count(p => p.DistanceTo(expected) < 1e-6)).IsEqualTo(1);
                await Assert.That(centers.Count(p => p.DistanceTo(expected) < 1e-6)).IsEqualTo(1);
            }
        }
    }

    [Test]
    public async Task Should_keep_the_identical_drilled_profile_on_the_opposite_plane()
    {
        var layout = CreateLayout(K(), Members(-100, 0), Drilled with { BothSides = true });
        await Assert.That(layout.Plates.Length).IsEqualTo(2);
        await Assert.That(layout.Packers.IsEmpty && layout.FarPackers.IsEmpty).IsTrue();
        var top = layout.Plates[0];
        var bottom = layout.Plates[1];
        await CheckSlab(top, 0, 0, 10);
        await CheckSlab(bottom, -100, -10, 0);
        var centers = await Centers(top.Region, 12);
        var back = await Centers(bottom.Region, 12);
        await Assert.That(top.Region.Outer.Segments.SequenceEqual(bottom.Region.Outer.Segments)).IsTrue();
        await Assert.That(back.SequenceEqual(centers)).IsTrue();
        for (var i = 0; i < centers.Length; i++)
            await Assert.That(top.Region.Holes[i].Segments.SequenceEqual(bottom.Region.Holes[i].Segments)).IsTrue();
        await Area(top.Region, 103792.80656363572 - 12 * HoleArea);
        await Area(bottom.Region, 103792.80656363572 - 12 * HoleArea);
    }

    [Test]
    public async Task Should_draw_the_plate_at_the_fitted_reaches_and_keep_the_typed_layout_distinct()
    {
        var fit = Drilled with { Setback = 8, Cutback = 15, FitHoles = 3 };
        var members = Members(-100, 0);
        var joint = K();
        var grown = CreateLayout(joint, members, fit);
        await Assert.That(grown.Reaches.SequenceEqual([100d, 320, 320])).IsTrue();
        await Assert.That(grown.Short.IsEmpty && grown.Bare.IsEmpty).IsTrue();
        var fitted = grown.Plates.Single().Region;
        var holes = await Centers(fitted, 9);
        await Assert.That(holes.Count(p => Math.Abs(p.Y) < 1e-6)).IsEqualTo(3);
        await Assert.That(holes.Count(p => p.Y > 50 && p.X > 0)).IsEqualTo(3);
        await Assert.That(holes.Count(p => p.Y > 50 && p.X < 0)).IsEqualTo(3);

        var typed = CreateLayout(joint, members, fit with { FitHoles = null });
        await Assert.That(typed.Reaches.SequenceEqual([260d, 260, 260])).IsTrue();
        var plain = typed.Plates.Single().Region;
        await Centers(plain, 12);
        await Assert.That(Top(fitted) - Top(plain)).IsGreaterThan(40d);
        await Assert.That(members.All(m => m.Reach == 260)).IsTrue();

        static double Top(PlanarProfileRegion region) => region.Outer.Segments.OfType<ProfileLine>().Max(s => s.Start.Y);
    }

    [Test]
    public async Task Should_stop_short_branch_holes_at_the_body_end_and_name_the_short_member_when_fitting()
    {
        var (joint, measured) = ShortBranch();
        var typed = CreateLayout(joint, measured, Drilled);
        var branch = BranchStations(typed);
        // The body runs along [50,170], so the 30 mm end allowance leaves
        // precisely [80,140], a single pitch measured down from the far end.
        await Assert.That(branch.SequenceEqual([80d, 140d])).IsTrue();
        var fitted = CreateLayout(joint, measured, Drilled with { FitHoles = 3 });
        var shorter = BranchStations(fitted);
        await Assert.That(shorter.Length).IsLessThan(3);
        await Assert.That(shorter.All(y => y <= 140 + 1e-6)).IsTrue();
        await Assert.That(fitted.Short.SequenceEqual([1])).IsTrue();
        await Assert.That(fitted.Reaches[1]).IsEqualTo(170d);

        static double[] BranchStations(JointPlateAssembly layout) =>
            [.. layout.Plates[0].Region.Holes.Select(HoleCenter).Where(p => p.Y > 50).Select(p => p.Y).Order()];
    }

    [Test]
    public async Task Should_leave_thirty_millimetres_at_both_ends_of_a_short_chord()
    {
        var measured = Members(-100, 0);
        measured[0] = Stock(-120, 200, -100, 0);
        var layout = CreateLayout(K(), measured, Drilled);
        var chord = layout.Plates[0].Region.Holes.Select(HoleCenter).Where(p => Math.Abs(p.Y) < 1e-6)
            .Select(p => p.X).Order().ToArray();
        // Five holes at pitch 60, centred in [-90,170].
        await Assert.That(chord.SequenceEqual([-80d, -20, 40, 100, 160])).IsTrue();
    }

    [Test]
    public async Task Should_cap_the_packer_at_the_short_branch_end_and_keep_the_rectangle_around_its_bores()
    {
        var (joint, measured) = ShortBranch();
        foreach (var drilled in new[] { false, true })
        {
            var layout = CreateLayout(joint, measured, drilled ? Drilled : new JointPlateSettings(10));
            var (member, slab) = layout.Packers.Single();
            await Assert.That(member).IsEqualTo(1);
            await CheckSlab(slab, 0, -10, 0);
            var region = slab.Region;
            await Assert.That(region.Outer.Segments.All(s => s is ProfileLine)).IsTrue();
            foreach (var line in region.Outer.Segments.Cast<ProfileLine>())
            {
                await Assert.That(line.Start.Y).IsLessThanOrEqualTo(170 + 1e-6);
                await Assert.That(line.End.Y).IsLessThanOrEqualTo(170 + 1e-6);
            }
            await Assert.That(region.Outer.GetSignedArea().Value).IsEqualTo(100 * 120d).Within(1e-3);
            await Area(region, 12000 - (drilled ? 2 * HoleArea : 0));
            var centers = await Centers(region, drilled ? 2 : 0);
            if (drilled)
                await Assert.That(centers.Select(p => p.Y).Order().SequenceEqual([80d, 140d])).IsTrue();
        }
    }

    [Test]
    public async Task Should_keep_the_recess_open_when_the_drilled_chord_packer_wraps_a_branch()
    {
        var measured = new[] { Stock(-500, 500, -90, -10), Stock(0, 400, -100, 0) };
        var layout = CreateLayout(Tee(), measured, Drilled);
        var (member, slab) = layout.Packers.Single();
        await Assert.That(member).IsEqualTo(0);
        await CheckSlab(slab, 0, -10, 0);
        var footprint = slab.Region.Outer;
        await Assert.That(footprint.Contains(new(0, -25)) == true).IsTrue();
        await Assert.That(footprint.Contains(new(0, 25)) == false).IsTrue();
        await Assert.That(footprint.Contains(new(100, 25)) == true).IsTrue();
        await Assert.That(footprint.Contains(new(-100, 25)) == true).IsTrue();
        var blank = 52000 - 2 * (260d / 310) * 5000 - 100 * 50;
        // Through members ignore the branch. The two holes at ±30 sit on
        // the branch start and remove only semicircles from the packer.
        // The four remaining centres lie wholly on the retained lobes.
        var centers = await Centers(slab.Region, 4);
        await Assert.That(centers.Select(p => p.X).Order().SequenceEqual([-150d, -90, 90, 150])).IsTrue();
        await Assert.That(footprint.Segments.OfType<ProfileArc>().Count()).IsGreaterThan(0);
        await Assert.That(footprint.GetSignedArea().Value).IsEqualTo(blank - HoleArea).Within(1e-3);
        await Area(slab.Region, blank - 5 * HoleArea);
    }

    private static async Task<Point2d[]> Centers(PlanarProfileRegion region, int count)
    {
        var loops = region.Holes.IsDefault ? [] : region.Holes;
        await Assert.That(loops.Length).IsEqualTo(count);
        foreach (var loop in loops)
        {
            await Assert.That(loop.Segments.All(s => s is ProfileArc)).IsTrue();
            await Assert.That(loop.GetSignedArea().Value).IsEqualTo(-HoleArea).Within(1e-6);
            foreach (var arc in loop.Segments.Cast<ProfileArc>())
                await Assert.That(arc.Radius).IsEqualTo(11d).Within(1e-8);
        }
        return [.. loops.Select(HoleCenter)];
    }

    private static Point2d HoleCenter(PlanarProfileLoop hole) => hole.Segments.OfType<ProfileArc>().First().Center;

    private static async Task Area(PlanarProfileRegion region, double expected)
    {
        await Assert.That(region.GetSignedArea().Value).IsEqualTo(expected).Within(1e-3);
    }

    private static async Task CheckSlab(JointPlateSlab slab, double z, double start, double end)
    {
        await Assert.That(slab.Plane.Origin.OffsetFrom(new(0, 0, z)).Length).IsLessThan(1e-9);
        await Assert.That(slab.Plane.XAxis).IsEqualTo(Frame3d.Identity.XAxis);
        await Assert.That(slab.Plane.YAxis).IsEqualTo(Frame3d.Identity.YAxis);
        await Assert.That(slab.From).IsEqualTo(start);
        await Assert.That(slab.To).IsEqualTo(end);
    }

    private static JointPlateJoint K() => CreateJoint(Frame3d.Identity,
        [new(new(-500, 0, 0), new(500, 0, 0)), new(default, new(300, 300, 0)), new(default, new(-300, 300, 0))]);

    private static JointPlateJoint Tee() => CreateJoint(Frame3d.Identity,
        [new(new(-500, 0, 0), new(500, 0, 0)), new(default, new(0, 300, 0))]);

    private static JointPlateMeasurement[] Members(double bottom, double top) =>
        [Stock(-500, 500, -100, 0), Stock(0, 400, bottom, top), Stock(0, 400, bottom, top)];

    private static (JointPlateJoint Joint, JointPlateMeasurement[] Bodies) ShortBranch() =>
        (Tee(), [Stock(-500, 500, -100, 0), Stock(50, 170, -90, -10)]);

    private static JointPlateMeasurement Stock(double start, double end, double bottom, double top) =>
        new(new Bounds3d(start, -50, bottom, end, 50, top), 100, top - bottom, 10, 260);
}
