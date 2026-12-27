// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays cad-geom/src/plate_layout_tests.rs and feature-frames/src/joint_plate_tests.rs
// through the public joint frame, axes, measurement and plate levels.

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateFrameTests
{
    private static readonly Frame3d Face = Frame3d.Identity.Translate(new(0, 0, 50));
    private static readonly LineSegment3d Chord = new(new(-500, 0, 0), new(500, 0, 0));

    private static LineSegment3d[] Braced(double offset) =>
    [
        Chord,
        new(new(0, offset, 0), new(300, offset + 300, 0)),
        new(new(0, offset, 0), new(-300, offset + 300, 0)),
    ];

    [Test]
    public async Task Should_use_all_pairwise_meets_on_the_support_plane()
    {
        var joint = JointPlateLayout.GetJointFrame(Face, Braced(0));
        await Assert.That(joint).IsEqualTo(Face);
        var shifted = JointPlateLayout.GetJointFrame(Face, Braced(.4));
        await Assert.That(Math.Abs(shifted.Origin.Y - .4 / 3)).IsLessThan(1e-12);
        await Assert.That(shifted.Origin.Z).IsEqualTo(50d);
        await Assert.That(() => JointPlateLayout.GetJointFrame(Face, Braced(2))).Throws<ArgumentException>();

        // Infinite lines can have a common crossing even if the finite branch stops short.
        var shortLine = new LineSegment3d(new(0, 5, 0), new(0, 40, 0));
        var meeting = JointPlateLayout.GetJointFrame(Face, [Chord, shortLine]);
        await Assert.That(meeting).IsEqualTo(Face);
        await Assert.That(() => JointPlateLayout.GetMemberAxes(meeting, shortLine)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_measure_from_the_joint_with_the_plate_normal_as_local_z()
    {
        var lines = Braced(0);
        var joint = JointPlateLayout.GetJointFrame(Face, lines);
        var chord = JointPlateLayout.GetMemberAxes(joint, Chord);
        await Assert.That(chord.Through).IsTrue();
        await Assert.That(chord.Direction).IsEqualTo(new Vector2d(1, 0));
        var c = 1 / Math.Sqrt(2);
        for (var i = 1; i < lines.Length; i++)
        {
            var line = lines[i];
            var branch = JointPlateLayout.GetMemberAxes(joint, line);
            var reverse = JointPlateLayout.GetMemberAxes(joint, new(line.End, line.Start));
            var x = i == 1 ? c : -c;
            await Assert.That(branch.Through).IsFalse();
            await Assert.That(reverse.Direction).IsEqualTo(branch.Direction);
            await Assert.That((branch.Direction - new Vector2d(x, c)).Length).IsLessThan(1e-12);
            var q = branch.ToLocal.Transform(new Point3d(300 * x, 300 * c, 50));
            await Assert.That(q.TryGetDistance(new(300, 0, 0), out var error)).IsTrue();
            await Assert.That(error.Value).IsLessThan(1e-9);
            var left = branch.ToLocal.Transform(new Point3d(-c, x, 51));
            await Assert.That(left.TryGetDistance(new(0, 1, 1), out var local)).IsTrue();
            await Assert.That(local.Value).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_distinguish_a_short_end_from_a_crossing_at_the_meeting_tolerance()
    {
        JointPlateAxes Read(double a, double b, double y) =>
            JointPlateLayout.GetMemberAxes(Face, new(new(a, y, 0), new(b, y, 0)));
        await Assert.That(Read(-.5, 5, 0).Through).IsFalse();
        await Assert.That(Read(Math.BitDecrement(-.5), 5, .5).Through).IsTrue();
        await Assert.That(Read(-5, .5, 0).Direction).IsEqualTo(new Vector2d(-1, 0));
        await Assert.That(() => Read(-5, 5, Math.BitIncrement(.5))).Throws<ArgumentException>();
        await Assert.That(() => Read(0, double.NaN, 0)).Throws<ArgumentException>();
        await Assert.That(() => Read(0, 1e6 + 1, 0)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_reject_parallel_missing_and_rising_members()
    {
        LineSegment3d[] lines = [Chord, new(new(0, 1, 0), new(20, 1, 0))];
        await Assert.That(() => JointPlateLayout.GetJointFrame(Face, lines)).Throws<ArgumentException>();
        lines[1] = new(default, new(300, 300, 1));
        await Assert.That(() => JointPlateLayout.GetJointFrame(Face, lines)).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.GetMemberAxes(Face, lines[1])).Throws<ArgumentException>();
        lines[1] = default;
        await Assert.That(() => JointPlateLayout.GetJointFrame(Face, lines)).Throws<ArgumentException>();
        await Assert.That(() => JointPlateLayout.GetJointFrame(Face, [Chord])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => JointPlateLayout.GetJointFrame(Face, new LineSegment3d[7])).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_project_and_lift_on_the_picked_wall_with_its_original_axes()
    {
        var created = Frame3d.TryCreate(Face.Origin, new(1, 0, 0), new(0, 0, 1), out var wall);
        await Assert.That(created).IsTrue();
        var joint = JointPlateLayout.GetJointFrame(wall,
            [new(new(-30, 8, 20), new(70, 8, 20)), new(new(4, 1, 20), new(4, 1, 60))]);
        await Assert.That(joint.Origin).IsEqualTo(new Point3d(4, 0, 20));
        var lifted = JointPlateLayout.Lift(joint, -5);
        await Assert.That(lifted.Origin).IsEqualTo(new Point3d(4, 5, 20));
        await Assert.That(lifted.XAxis).IsEqualTo(wall.XAxis);
        await Assert.That(lifted.YAxis).IsEqualTo(wall.YAxis);
        await Assert.That(() => JointPlateLayout.Lift(joint, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => JointPlateLayout.Lift(joint, 2e6)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_read_rectangular_sections_in_either_order_and_refuse_rotated_tubes()
    {
        var axes = JointPlateLayout.GetMemberAxes(Face, Chord);
        JointPlateMember Read(double width, double height, double radius = 5) =>
            JointPlateLayout.MeasureMember(axes, new(-500, 10 - width * .5, -height, 500, 10 + width * .5, 0), 100, 200, radius, 260);

        var horizontal = Read(200, 100);
        await Assert.That(horizontal.Width).IsEqualTo(200d);
        await Assert.That(horizontal.Flat).IsEqualTo(190d);
        await Assert.That(horizontal.Side).IsEqualTo(10d);
        await Assert.That(horizontal.SupportStart).IsEqualTo(0d);
        await Assert.That(horizontal.Strip.Start).IsNull();
        await Assert.That(Read(100 * (1 + 1e-9), 200).Reach).IsEqualTo(260d);
        await Assert.That(() => Read(100.001, 200)).Throws<NotSupportedException>();
        await Assert.That(() => Read(200, 100, 101)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Read(100, double.NaN)).Throws<ArgumentException>();

        var branch = JointPlateLayout.GetMemberAxes(Face, Braced(0)[1]);
        var member = JointPlateLayout.MeasureMember(branch, new(-35, -50, -100, 420, 50, 0), 100, 100, 10, 260);
        await Assert.That(member.SupportStart).IsEqualTo(-35d);
        await Assert.That(member.End).IsEqualTo(420d);
        await Assert.That(member.Flat).IsEqualTo(80d);
    }

    [Test]
    public async Task Should_extrude_outwards_and_keep_gaps_in_member_order()
    {
        var axes = JointPlateLayout.GetMemberAxes(Face, Chord);
        var a = JointPlateLayout.MeasureMember(axes, new(-500, -50, -100, 500, 50, 0), 100, 100, 10, 260);
        var b = a with { Top = -.25, Bottom = -110 };
        var levels = JointPlateLayout.GetLevels([a, b], 8);
        await Assert.That(levels.NearPlate).IsEqualTo((0d, 8d));
        await Assert.That(levels.FarPlate).IsEqualTo((-8d, 0d));
        await Assert.That(levels.NearGaps[0]).IsEqualTo(0d);
        await Assert.That(levels.NearGaps[1]).IsEqualTo(.25);
        await Assert.That(levels.FarGaps[0]).IsEqualTo(10d);
        await Assert.That(levels.FarGaps[1]).IsEqualTo(0d);
        var thin = JointPlateLayout.GetThinGaps([0, 1e-9, 1e-6, 2e-6, .3, .4999, .5, 10]);
        await Assert.That(thin.Count).IsEqualTo(3);
        await Assert.That(thin[0]).IsEqualTo((3, 2e-6));
        await Assert.That(thin[1]).IsEqualTo((4, .3));
        await Assert.That(thin[2]).IsEqualTo((5, .4999));
        await Assert.That(() => JointPlateLayout.GetLevels([a, b], 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => JointPlateLayout.GetLevels([a, b with { Top = double.NaN }], 1)).Throws<ArgumentException>();
    }
}
