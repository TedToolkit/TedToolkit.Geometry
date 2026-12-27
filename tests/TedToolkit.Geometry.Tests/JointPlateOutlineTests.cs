// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Analytic plate_layout_tests.rs::plate_outline controls and circle witnesses.

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateOutlineTests
{
    private static readonly JointPlateOutlineLimits Limits = new(1500, .5, Math.PI - 1e-6, Math.PI / 180);

    [Test]
    public async Task Should_read_both_ends_of_the_through_strip_in_counterclockwise_order()
    {
        // plate_outline_of_a_t_joint: a through horizontal and an upward member.
        var across = new JointPlateArm(new(new(1, 0), 0, 100, null), 260);
        var up = new JointPlateArm(new(new(0, 1), 0, 100, 0), 260);
        var plate = Draw([up, across]);
        var segments = plate.Boundary.Segments;
        await Assert.That(plate.ArcRefused || plate.CutbackLimited).IsFalse();
        await Assert.That(segments.Length).IsEqualTo(3);
        await Assert.That(segments[0].Start).IsEqualTo(new Point2d(260, -50));
        await Assert.That(segments[1].Start).IsEqualTo(new Point2d(0, 260));
        await Assert.That(segments[2].Start).IsEqualTo(new Point2d(-260, -50));
        await Area(plate, 80600);

        // Reverse the ray for the second end, retaining the strip's authored offset.
        var shifted = Draw([across with { Strip = across.Strip with { Side = 7 } }, up]);
        await Assert.That(shifted.Boundary.Segments[0].Start).IsEqualTo(new Point2d(260, -43));
        await Assert.That(shifted.Boundary.Segments[2].Start).IsEqualTo(new Point2d(-260, -43));
        await Area(shifted, 78780);
    }

    [Test]
    public async Task Should_distinguish_small_gaps_from_absent_area()
    {
        // plate_outline_refuses_members_too_close_and_no_plate.
        var through = East with { Strip = East.Strip with { Start = null } };
        var angle = Math.PI / 360;
        var close = North with { Strip = North.Strip with { Direction = new(Math.Cos(angle), Math.Sin(angle)) } };
        var invalid = North with { Strip = North.Strip with { Direction = new(double.NaN, double.NaN) } };
        await Refused([through, close], JointPlateOutlineRefusal.MembersTooClose);
        await Refused([East], JointPlateOutlineRefusal.MembersTooClose);
        await Refused([], JointPlateOutlineRefusal.NoPlate);
        await Refused([through], JointPlateOutlineRefusal.NoPlate);
        // The native ray guard maps NaN angles to zero before checking the gaps.
        await Refused([through, invalid], JointPlateOutlineRefusal.MembersTooClose);
        await Refused([East, North], JointPlateOutlineRefusal.NoPlate, new(false, 15, default));
    }

    [Test]
    public async Task Should_snap_two_ends_along_their_outside_lines_only_below_the_strict_circle_limit()
    {
        var taller = North with { Reach = 12 };
        var shape = new JointPlateOutlineShape(true, 0, default);
        var edge = Limits with { ArcTolerance = 2, MinGap = Math.PI / 2 };
        var fallback = Draw([East, taller], shape, edge);
        await Assert.That(fallback.ArcRefused).IsTrue();
        await Assert.That(fallback.Boundary.Segments.All(s => s is ProfileLine)).IsTrue();
        await Area(fallback, 84);

        // The centre lies at (-2,-2). The second end slides back two
        // along its line to (-2,10), instead of crossing to the other root.
        var plate = Draw([taller, East], shape, edge with { ArcTolerance = Math.BitIncrement(2) });
        await Assert.That(plate.ArcRefused).IsFalse();
        var arc = (ProfileArc)plate.Boundary.Segments[0];
        await Assert.That(arc.Center).IsEqualTo(new Point2d(-2, -2));
        await Assert.That(arc.Radius).IsEqualTo(12);
        await Assert.That(arc.StartAngleRadians).IsEqualTo(0);
        await Assert.That(arc.SweepRadians).IsEqualTo(Math.PI / 2);
        await Assert.That(plate.Boundary.Segments[1].Start).IsEqualTo(new Point2d(-2, 10));
        await Assert.That(plate.Boundary.IsClosed(1e-10)).IsTrue();
        await Area(plate, 36 * Math.PI);
    }

    [Test]
    public async Task Should_fit_the_common_radius_and_keep_the_wrapping_arc_counterclockwise()
    {
        var x = East with { Strip = East.Strip with { Start = null } };
        var y = North with { Strip = North.Strip with { Start = null } };
        var shape = new JointPlateOutlineShape(true, 0, default);
        var circle = Draw([y, x], shape);
        await Assert.That(circle.ArcRefused).IsFalse();
        await Assert.That(circle.Boundary.Segments.Length).IsEqualTo(4);
        foreach (var s in circle.Boundary.Segments)
        {
            var arc = (ProfileArc)s;
            await Assert.That(arc.Center).IsEqualTo(default(Point2d));
            await Assert.That(arc.Radius).IsEqualTo(10);
            await Assert.That(arc.SweepRadians).IsEqualTo(Math.PI / 2).Within(1e-12);
        }
        await Area(circle, 100 * Math.PI);

        var shortY = y with { Reach = 9 };
        var oval = Draw([x, shortY], shape);
        await Assert.That(oval.ArcRefused).IsTrue();
        await Area(oval, 180);
        var fit = Draw([x, shortY], shape, Limits with { ArcTolerance = .6 });
        await Assert.That(fit.ArcRefused).IsFalse();
        await Area(fit, 90.5 * Math.PI);
    }

    [Test]
    public async Task Should_fall_back_to_original_corners_after_a_second_turn_or_a_missed_outside_edge()
    {
        // The four corners lie exactly on r=5. In direction order they
        // traverse two turns around that centre, even though area is positive.
        JointPlateArm[] twice =
        [
            new(new(new(1, 0), 0, 4, 0), 5), new(new(new(0, 1), 4, 4, 0), 3),
            new(new(new(-1, 0), 4, 4, 0), 3), new(new(new(0, -1), -4, 4, 0), 3),
        ];
        var shape = new JointPlateOutlineShape(true, 0, default);
        var winding = Draw(twice, shape);
        await Assert.That(winding.ArcRefused).IsTrue();
        await Area(winding, 24);

        // One turn and a generous tolerance, but y=-5 misses the fitted
        // circle (cy≈−1.377, r≈3.027). Even the first corner stays put.
        var unit = Math.Sqrt(.5);
        JointPlateArm[] miss =
        [
            East with { Reach = 1 }, new(new(new(unit, unit), 0, 4, 0), Math.Sqrt(8)),
            North with { Reach = 1 }, new(new(new(-1, 0), 0, 10, 0), 1),
        ];
        var straight = Draw(miss);
        var refused = Draw(miss, shape, Limits with { ArcTolerance = 20 });
        await Assert.That(refused.ArcRefused).IsTrue();
        await Assert.That(refused.Boundary.Segments.SequenceEqual(straight.Boundary.Segments)).IsTrue();
        await Area(refused, 8);
    }

    [Test]
    public async Task Should_bridge_remote_meetings_and_clip_before_applying_the_shared_cut_budget()
    {
        // The outside lines meet at (-12,-12), radius 16.97. Reach 12 plus
        // width 4 falls short, whereas 13 plus 4 keeps the two radial sides.
        var a = East with { Strip = East.Strip with { Side = -10 } };
        var b = North with { Strip = North.Strip with { Side = 10 } };
        var arc = new JointPlateOutlineShape(true, 0, default);
        var bridged = Draw([a, b], arc, Limits with { MaxReach = 12 });
        await Assert.That(bridged.Boundary.Segments.Length).IsEqualTo(2);
        await Area(bridged, 121 * Math.PI - 242);
        var sector = Draw([a, b], arc, Limits with { MaxReach = 13 });
        await Assert.That(sector.Boundary.Segments.Length).IsEqualTo(3);
        await Area(sector, 121 * Math.PI);

        // x+y=8 clipped to x,y≥−1 leaves legs of length ten. Each
        // chamfer takes .45 of the shorter adjacent leg on both sides.
        var triangle = Draw([East, North], new(false, 1, default));
        await Area(triangle, 50);
        var cut = Draw([East, North], new(false, 1, new(50, 170 * Math.PI / 180, .45)));
        await Assert.That(cut.CutbackLimited).IsTrue();
        await Assert.That(cut.Boundary.Segments.Length).IsEqualTo(6);
        await Area(cut, 50 - .5 * 4.5 * 4.5 * (1 + Math.Sqrt(2)));
    }

    private static JointPlateArm East => new(new(new(1, 0), 0, 4, 0), 10);
    private static JointPlateArm North => new(new(new(0, 1), 0, 4, 0), 10);

    private static JointPlateOutline Draw(ReadOnlySpan<JointPlateArm> arms, JointPlateOutlineShape shape = default,
        JointPlateOutlineLimits? limits = null) =>
        JointPlateLayout.TryCreateOutline(arms, shape, limits ?? Limits, out var outline, out var refusal)
            ? outline : throw new InvalidOperationException($"Unexpected layout refusal: {refusal}");

    private static async Task Refused(JointPlateArm[] arms, JointPlateOutlineRefusal reason,
        JointPlateOutlineShape shape = default)
    {
        var drawn = JointPlateLayout.TryCreateOutline(arms, shape, Limits, out var outline, out var refusal);
        await Assert.That(drawn).IsFalse();
        await Assert.That(outline).IsNull();
        await Assert.That(refusal).IsEqualTo((JointPlateOutlineRefusal?)reason);
    }

    private static async Task Area(JointPlateOutline plate, double expected)
    {
        await Assert.That(plate.Boundary.GetSignedArea().Value).IsEqualTo(expected).Within(1e-7);
    }
}
