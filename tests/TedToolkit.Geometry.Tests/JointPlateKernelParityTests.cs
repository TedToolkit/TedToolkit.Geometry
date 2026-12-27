// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// cad-geom/src/plate_layout_tests.rs::tilted, plane_point_and_to_local_round_trip_on_a_tilted_plane
// and line_in_plane_gives_ends_and_direction through the public plate frame.

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateKernelParityTests
{
    [Test]
    public async Task Should_measure_the_same_joint_on_a_thirty_degree_wall_and_seven_above_it()
    {
        var c = Math.Sqrt(.75);
        if (!Frame3d.TryCreate(new(1, 2, 3), new(1, 0, 0), new(0, c, .5), out var face))
            throw new InvalidOperationException("The authored plane must be orthonormal.");

        var q = face.EvaluatePlane(new(4, 6));
        await Near(q, new(5, 2 + 6 * c, 6));
        var high = JointPlateLayout.Lift(face, 7);
        var up = high.EvaluatePlane(new(4, 6));
        await Near(up, new(5, 2 + 6 * c - 3.5, 6 + 7 * c));
        await Assert.That(face.DropToPlane(up).DistanceTo(new(4, 6))).IsLessThan(1e-12);

        // On the inclined plane the first line is (-3,1) to (5,1).
        // Moving the crossing line along the normal keeps the joint at (0,1).
        var across = new LineSegment3d(face.EvaluatePlane(new(-3, 1)), face.EvaluatePlane(new(5, 1)));
        var rising = new LineSegment3d(high.EvaluatePlane(new(0, -5)), high.EvaluatePlane(new(0, 5)));
        var joint = JointPlateLayout.GetJointFrame(face, [across, rising]);
        await Near(joint.Origin, new(1, 2 + c, 3.5));
        var member = JointPlateLayout.GetMemberAxes(joint, across);
        await Assert.That(member.Through).IsTrue();
        await Assert.That((member.Direction - new Vector2d(1, 0)).Length).IsLessThan(1e-15);
        await Near(member.ToLocal.Transform(up), new(4, 5, 7));

        var outOfPlane = new LineSegment3d(across.Start, JointPlateLayout.Lift(face, 1).EvaluatePlane(new(297, 1)));
        await Assert.That(() => JointPlateLayout.GetMemberAxes(joint, outOfPlane)).Throws<ArgumentException>();
    }

    private static async Task Near(Point3d point, Point3d expected)
    {
        await Assert.That(point.TryGetDistance(expected, out var distance)).IsTrue();
        await Assert.That(distance.Value).IsLessThan(1e-12);
    }
}
