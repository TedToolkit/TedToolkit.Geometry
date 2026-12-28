// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Layout witnesses from feature-frames/src/joint_plate_tests.rs and the member-wise
// Boolean and layout notes of feature-frames/src/ops/frame_joint_plate.rs.

using static TedToolkit.Geometry.JointPlateLayout;

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateLimitTests
{
    // crossing_chords_split_into_two, with both packer sets actually cut.
    [Test]
    public async Task Should_preserve_both_disconnected_chord_slabs_and_subtract_their_own_bores_on_each_side()
    {
        var joint = CreateJoint(Frame3d.Identity,
            [new(new(-500, 0, 0), new(500, 0, 0)), new(new(0, -500, 0), new(0, 500, 0))]);
        JointPlateMeasurement[] cross = [Stock(-500, 500, -90, -10), Stock(-500, 500, -100, 0)];
        var plain = CreateLayout(joint, cross, new(10, BothSides: true));
        var drilled = CreateLayout(joint, cross, new(10, BothSides: true, Holes: new JointPlateHoleSpec(22, 30, 60, 30)));
        await Assert.That(drilled.Plates[0].Region.Holes.Length).IsEqualTo(12);
        foreach (var far in new[] { false, true })
        {
            var full = far ? plain.FarPackers : plain.Packers;
            var pieces = far ? drilled.FarPackers : drilled.Packers;
            await Assert.That(full.Length).IsEqualTo(2);
            await Assert.That(pieces.Length).IsEqualTo(2);
            foreach (var sign in new[] { -1, 1 })
            {
                var before = full.Single(p => sign * p.Slab.Region.Outer.Segments[0].Start.X > 0);
                var after = pieces.Single(p => sign * p.Slab.Region.Outer.Segments[0].Start.X > 0);
                await Assert.That(before.Member).IsEqualTo(0);
                await Assert.That(after.Member).IsEqualTo(0);
                await Assert.That(after.Slab.Plane).IsEqualTo(joint.Frame);
                await Assert.That(after.Slab.From).IsEqualTo(far ? -100d : -10d);
                await Assert.That(after.Slab.To).IsEqualTo(far ? -90d : 0d);

                // One lobe has area ∫(210−|y|) dy on [-50,50].
                await Area(before.Slab.Region.Outer, 18500);
                var region = after.Slab.Region;
                await Area(region.Outer, 18500);
                await Assert.That(region.Holes.Length).IsEqualTo(3);
                await Assert.That(Math.Abs(region.GetSignedArea().Value - (18500 - 3 * 121 * Math.PI))).IsLessThan(1e-3);
                foreach (var hole in region.Holes)
                {
                    var center = ((ProfileArc)hole.Segments[0]).Center;
                    await Assert.That(sign * center.X).IsGreaterThan(50d);
                    await Assert.That(Math.Abs(center.Y)).IsLessThan(1e-9);
                    await Area(hole, -121 * Math.PI);
                }
            }
        }
    }

    [Test]
    public async Task Should_keep_the_arc_and_cutback_notes_separate_from_members_without_a_hole_line()
    {
        var joint = CreateJoint(Frame3d.Identity,
            [new(new(-500, 0, 0), new(500, 0, 0)), new(default, new(300, 300, 0)), new(default, new(-300, 300, 0))]);
        // corners_off_one_circle_refuse_the_arc: only the first brace ends at 200.
        JointPlateMeasurement[] measured =
        [
            Stock(-500, 500, -100, 0), Stock(0, 400, -100, 0) with { Reach = 200 }, Stock(0, 400, -100, 0),
        ];
        var shape = new JointPlateSettings(10, Arc: true, Cutback: 400);
        var plain = CreateLayout(joint, measured, shape);
        await Assert.That(plain.ArcRefused && plain.CutbackLimited).IsTrue();
        await Assert.That(plain.Bare.IsEmpty).IsTrue();
        var pattern = new JointPlateHoleSpec(22, 30, 60, 30, 80);
        // ±40 lies beyond (80−22)/2. The recipe uses the flat face for every row.
        var bare = CreateLayout(joint, measured, shape with { Holes = pattern });
        await Assert.That(bare.ArcRefused && bare.CutbackLimited).IsTrue();
        await Assert.That(bare.Bare.SequenceEqual([0, 1, 2])).IsTrue();
        await Assert.That(bare.Short.IsEmpty && bare.Plates[0].Region.Holes.IsEmpty).IsTrue();
        await Assert.That(bare.Plates[0].Region.Outer.Segments.SequenceEqual(plain.Plates[0].Region.Outer.Segments)).IsTrue();

        var capped = CreateLayout(joint, measured, new(10, Holes: pattern, FitHoles: 3));
        await Assert.That(capped.Reaches.SequenceEqual([500d, 400, 400])).IsTrue();
        await Assert.That(capped.Short.SequenceEqual([0, 1, 2])).IsTrue();
        await Assert.That(capped.Bare.SequenceEqual([0, 1, 2])).IsTrue();
        await Assert.That(() => CreateLayout(joint, measured, new(10, Holes: pattern with { Band = JointPlateHoleBand.Whole })))
            .Throws<ArgumentException>();
    }

    // k_setback_and_cutback, cutback_is_limited_with_a_note and setback_trims_an_arc_exactly.
    [Test]
    public async Task Should_keep_the_eight_ordered_cut_faces_and_limit_short_legs_before_trimming_a_quarter_disc()
    {
        var k = CreateOutline(K(), setback: 8, cutback: 15);
        await Corners(k, [new(238.8582, -42), new(251.6551, -24.3744), new(191.7533, 159.5714), new(158.3167, 183.8478),
            new(-158.3167, 183.8478), new(-191.7533, 159.5714), new(-251.6551, -24.3744), new(-238.8582, -42)]);
        await Assert.That(k.CutbackLimited || k.ArcRefused).IsFalse();
        await Area(k.Boundary, 98707.1291);

        JointPlateMember[] elbow = [Arm(0, start: -50), Arm(90, start: -50)];
        var cut = CreateOutline(elbow, cutback: 400);
        await Assert.That(cut.CutbackLimited).IsTrue();
        await Corners(cut, [new(120.5, -50), new(161.3586, 48.6414), new(48.6414, 161.3586),
            new(-50, 120.5), new(-50, 89.5), new(89.5, -50)]);
        await Area(cut.Boundary, 24559.4003);

        var inset = CreateOutline(elbow, arc: true, setback: 8);
        var arc = inset.Boundary.Segments.OfType<ProfileArc>().Single();
        var x = Math.Sqrt(310 * 310 - 64) - 50;
        await Assert.That(arc.Center.DistanceTo(new(-50, -50))).IsLessThan(1e-3);
        await Assert.That(arc.Radius).IsEqualTo(310d).Within(1e-3);
        await Assert.That(arc.SweepRadians).IsGreaterThan(0d);
        await Assert.That(arc.Start.DistanceTo(new(x, -42))).IsLessThan(1e-3);
        await Assert.That(arc.End.DistanceTo(new(-42, x))).IsLessThan(1e-3);
    }

    // open_side_corners_slide_onto_the_arc_along_their_edge: unequal braces
    // keep both chord ends on y = -50 while their neighbouring arcs move.
    [Test]
    public async Task Should_recover_the_edge_runs_from_the_fitted_arc_and_the_straight_weld_edge()
    {
        var members = K();
        members[1] = members[1] with { Reach = 261 };
        var outline = CreateOutline(members, arc: true);
        await Assert.That(outline.ArcRefused || outline.CutbackLimited).IsFalse();
        var sides = outline.Boundary.Segments;
        var right = (ProfileArc)sides[0];
        var left = (ProfileArc)sides[2];
        var bottom = (ProfileLine)sides[^1];
        await Assert.That(bottom.Start.Y).IsEqualTo(-50d).Within(1e-9);
        await Assert.That(bottom.End.Y).IsEqualTo(-50d).Within(1e-9);
        var angle = Math.Asin((50 - right.Center.Y) / right.Radius);
        var exposed = bottom.End.X - bottom.Start.X + right.Radius * (angle - right.StartAngleRadians) +
            left.Radius * (left.StartAngleRadians + left.SweepRadians - (Math.PI - angle));
        var runs = GetEdgeRuns(members, outline.Boundary);
        await Assert.That(Math.Abs(runs.PerMember[0] - exposed)).IsLessThan(1e-3);
    }

    // outlines_are_simple_loops: 9 examples and 24 sideways offsets, each
    // with the seven authored treatments. Validate crossings on independent
    // chords rather than asking CreateOutline's own analytic classifier again.
    [Test]
    public async Task Should_keep_the_accepted_shifted_plates_simple_and_refuse_the_crossed_corner()
    {
        var east = Arm(0, true);
        var north = Arm(90);
        var tee = new[] { east, north };
        var far = Arm(179.9) with { Width = 60, Flat = 40 };
        List<JointPlateMember[]> layouts =
        [
            K(), [Arm(0, start: -50), Arm(90, start: -50)], [east with { Reach = 100 }, north with { Reach = 100 }],
            tee, [east, Arm(90, true)], [east with { Side = 10 }, Arm(45), Arm(135)],
            [east, Arm(45, reach: 261), Arm(135)], [Arm(0), north, far],
            [east with { Side = 10, Reach = 100 }, north with { Reach = 100 }],
        ];
        foreach (var standard in new[] { K(), tee })
        foreach (var slot in new[] { 0, 1 })
        foreach (var offset in new[] { -1500, -1200, -600, 600, 1200, 1500 })
        {
            JointPlateMember[] copy = [.. standard];
            copy[slot] = copy[slot] with { Side = offset };
            layouts.Add(copy);
        }
        (bool Arc, double Setback, double Cutback)[] settings =
        [
            (false, 0, 0), (true, 0, 0), (false, 8, 15), (false, 0, 400),
            (false, 49, 0), (true, 8, 0), (true, 0, 15),
        ];
        var accepted = 0;
        foreach (var members in layouts)
        foreach (var (arc, setback, cutback) in settings)
        {
            JointPlateOutline outline;
            try
            {
                outline = CreateOutline(members, arc, setback, cutback);
            }
            catch (ArgumentException)
            {
                // Some offsets cross, or the 49 mm inset consumes the 60 mm member.
                continue;
            }
            await Assert.That(outline.Boundary.IsClosed(1e-9)).IsTrue();
            await Assert.That(SimpleByChords(outline.Boundary)).IsTrue();
            accepted++;
        }
        await Assert.That(accepted).IsGreaterThanOrEqualTo(100);
        var crossed = K();
        crossed[1] = crossed[1] with { Side = -1200 };
        // The branch swings behind the joint. The raw corners still enclose
        // positive area, but the remote arm crosses the chord's underside.
        var drawn = TryCreateOutline([.. crossed.Select(m => new JointPlateArm(m.Strip, m.Reach))], default,
            new(1500, .5, Math.PI - 1e-6, Math.PI / 180), out var raw, out _);
        await Assert.That(drawn).IsTrue();
        await Assert.That(SimpleByChords(raw!.Boundary)).IsFalse();
        await Assert.That(() => CreateOutline(crossed)).Throws<ArgumentException>();
    }

    private static bool SimpleByChords(PlanarProfileLoop boundary)
    {
        // cad-geom/src/sketch.rs::seg_chords, seg_polyline at 0.01 mm.
        var points = new List<Point2d>();
        foreach (var segment in boundary.Segments)
        {
            var count = 1;
            if (segment is ProfileArc arc)
            {
                var tolerance = Math.Max(.01, Math.Abs(arc.Radius) * 1e-6);
                var step = tolerance < arc.Radius ? 2 * Math.Acos(1 - tolerance / arc.Radius) : Math.Tau / 8;
                count = Math.Clamp((int)Math.Ceiling(Math.Abs(arc.SweepRadians) / step), 2, 4096);
            }
            for (var i = 1; i <= count; i++)
                points.Add(segment.Evaluate((double)i / count));
        }
        var chords = points.Select((p, i) => new ProfileLine(p, points[(i + 1) % points.Count])).ToArray();
        for (var i = 0; i < chords.Length; i++)
        for (var j = i + 2; j < chords.Length; j++)
        {
            if (i == 0 && j == chords.Length - 1)
                continue;
            var first = chords[i];
            var second = chords[j];
            var a = first.Start;
            var b = first.End;
            var c = second.Start;
            var d = second.End;
            if (PlateLinesMeet(a, b.OffsetFrom(a), c, d.OffsetFrom(c)) is { } point &&
                Inside(point, a, b) && Inside(point, c, d))
                return false;
            if (SegmentDistance(first, c) <= 1e-9 || SegmentDistance(first, d) <= 1e-9 ||
                SegmentDistance(second, a) <= 1e-9 || SegmentDistance(second, b) <= 1e-9)
                return false;
        }
        return true;

        static bool Inside(Point2d p, Point2d a, Point2d b) =>
            p.OffsetFrom(a).Dot(b.OffsetFrom(a)) > 0 && p.OffsetFrom(b).Dot(a.OffsetFrom(b)) > 0;
    }

    private static JointPlateMeasurement Stock(double lo, double hi, double low, double high) =>
        new(new Bounds3d(lo, -50, low, hi, 50, high), 100, high - low, 10, 260);

    private static JointPlateMember Arm(double degrees, bool through = false, double start = 0, double reach = 260)
    {
        var angle = degrees * Math.PI / 180;
        return JointPlateMember.Unmeasured(new(Math.Cos(angle), Math.Sin(angle)), 0, 100, 80, through, start, reach);
    }

    private static JointPlateMember[] K() => [Arm(0, true), Arm(45), Arm(135)];

    private static async Task Corners(JointPlateOutline outline, Point2d[] expected)
    {
        var segments = outline.Boundary.Segments;
        await Assert.That(segments.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < segments.Length; i++)
            await Assert.That(segments[i].Start.DistanceTo(expected[i])).IsLessThan(1e-3);
    }

    private static async Task Area(PlanarProfileLoop boundary, double expected) =>
        await Assert.That(boundary.GetSignedArea().Value).IsEqualTo(expected).Within(1e-3);
}
