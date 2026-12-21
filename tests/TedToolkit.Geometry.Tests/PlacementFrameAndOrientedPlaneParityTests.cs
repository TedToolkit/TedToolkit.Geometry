// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class PlacementFrameAndOrientedPlaneParityTests
{
    // cad-geom::frame::a_z_frame_is_proper_takes_the_shortest_turn_and_keeps_a_given_x.
    [Test]
    public async Task Should_preserve_the_shortest_turn_for_world_axes()
    {
        await Assert.That(Transform3d.TryCreateZFrame(new(0, 0, 2), null, out var positive, out var refusal)).IsTrue();
        await Assert.That(refusal).IsEqualTo(ZFrameRefusal.None);
        await Assert.That(positive).IsEqualTo(Transform3d.Identity);
        await Assert.That(Transform3d.TryCreateZFrame(new(3, 0, 0), null, out var quarter, out _)).IsTrue();
        await Assert.That(quarter.XAxis).IsEqualTo(new Vector3d(0, 0, -1));
        await Assert.That(quarter.YAxis).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(quarter.ZAxis).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(Transform3d.TryCreateZFrame(new(0, 0, -1), null, out var half, out _)).IsTrue();
        await Assert.That(half.XAxis).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(half.YAxis).IsEqualTo(new Vector3d(0, -1, 0));
        await Assert.That(half.ZAxis).IsEqualTo(new Vector3d(0, 0, -1));
        await Assert.That(Transform3d.TryCreateZFrame(new(1e-7, 0, -1), null, out var nearHalf, out _)).IsTrue();
        await Assert.That(nearHalf).IsEqualTo(half);
        await Assert.That(Transform3d.TryCreateZFrame(new(0, 0, double.Epsilon), null, out var tiny, out _)).IsTrue();
        await Assert.That(tiny).IsEqualTo(Transform3d.Identity);
    }

    [Test]
    [Arguments(1d, 1d, 1d)]
    [Arguments(2e-6, 0d, -1d)]
    [Arguments(0d, 3e-6, -1d)]
    [Arguments(1e300, 1e300, 1e300)]
    [Arguments(1e-300, 1e-300, 1e-300)]
    public async Task Should_keep_a_proper_frame_and_its_requested_axis(double x, double y, double z)
    {
        var direction = new Vector3d(x, y, z);
        await Assert.That(Transform3d.TryCreateZFrame(direction, null, out var frame, out _)).IsTrue();
        await Assert.That(frame.XAxis.LengthSquared).IsEqualTo(1d).Within(1e-12);
        await Assert.That(frame.YAxis.LengthSquared).IsEqualTo(1d).Within(1e-12);
        await Assert.That(frame.ZAxis.LengthSquared).IsEqualTo(1d).Within(1e-12);
        await Assert.That(frame.XAxis.Dot(frame.YAxis)).IsEqualTo(0d).Within(1e-12);
        await Assert.That(frame.XAxis.Dot(frame.ZAxis)).IsEqualTo(0d).Within(1e-12);
        await Assert.That(frame.YAxis.Dot(frame.ZAxis)).IsEqualTo(0d).Within(1e-12);
        await Assert.That(frame.XAxis.Cross(frame.YAxis).Dot(frame.ZAxis)).IsGreaterThanOrEqualTo(1 - 1e-12);
        var unit = direction.Divide(direction.MaximumMagnitude);
        unit = unit.Divide(Math.Sqrt(unit.LengthSquared));
        await Assert.That(frame.ZAxis.Subtract(unit).Length).IsLessThan(1e-15);
        var turnAxis = new Vector3d(0, 0, 1).Cross(frame.ZAxis);
        await Assert.That(frame.Transform(turnAxis).Subtract(turnAxis).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_keep_the_perpendicular_part_of_x_and_refuse_parallel_references()
    {
        await Assert.That(Transform3d.TryCreateZFrame(new(0, 0, 1), new(1, 1, 5), out var frame, out _)).IsTrue();
        var s = 1 / Math.Sqrt(2);
        await Assert.That(frame.XAxis.Subtract(new(s, s, 0)).Length).IsLessThan(1e-12);
        await Assert.That(frame.YAxis.Subtract(new(-s, s, 0)).Length).IsLessThan(1e-12);
        await Assert.That(Transform3d.TryCreateZFrame(default, null, out _, out var invalid)).IsFalse();
        await Assert.That(invalid).IsEqualTo(ZFrameRefusal.NoZ);
        await Assert.That(Transform3d.TryCreateZFrame(new(double.NaN, 0, 1), null, out _, out invalid)).IsFalse();
        await Assert.That(invalid).IsEqualTo(ZFrameRefusal.NoZ);
        await Assert.That(Transform3d.TryCreateZFrame(new(0, 0, 1), default(Vector3d), out _, out invalid)).IsFalse();
        await Assert.That(invalid).IsEqualTo(ZFrameRefusal.NoX);
        await Assert.That(Transform3d.TryCreateZFrame(new(0, 0, 1), new(double.PositiveInfinity, 0, 0), out _, out invalid)).IsFalse();
        await Assert.That(invalid).IsEqualTo(ZFrameRefusal.NoX);
        await Assert.That(Transform3d.TryCreateZFrame(new(0, 0, 1), new(0, 0, -3), out _, out invalid)).IsFalse();
        await Assert.That(invalid).IsEqualTo(ZFrameRefusal.XAlongZ);
        await Assert.That(Transform3d.TryCreateZFrame(new(0, 0, 1), new(1e-10, 0, 1), out _, out invalid)).IsFalse();
        await Assert.That(invalid).IsEqualTo(ZFrameRefusal.XAlongZ);
    }

    // cad-geom::plane_geom::oriented_face_matching_preserves_alignment_and_height_boundaries.
    [Test]
    public async Task Should_use_exclusive_orientation_and_inclusive_plane_height()
    {
        var origin = new Point3d(3, 5, 7);
        var plane = new PlanarSurface3d(origin, new(1, 0, 0), new(0, 1, 0));
        var normal = new Vector3d(0, 0, 1);
        await Assert.That(plane.MatchesOrientedFace(new(100, -20, 7.25), normal, .5, .25)).IsTrue();
        await Assert.That(plane.MatchesOrientedFace(new(100, -20, 6.75), normal, .5, .25)).IsTrue();
        await Assert.That(plane.MatchesOrientedFace(new(3, 5, 7.5), normal, .5, .25)).IsFalse();
        await Assert.That(plane.MatchesOrientedFace(origin, normal.Scale(-1), .5, .25)).IsFalse();
        await Assert.That(plane.MatchesOrientedFace(origin, normal, 1, .25)).IsFalse();
        await Assert.That(plane.MatchesOrientedFace(origin, new(1, 0, 0), 0, .25)).IsFalse();
    }
}
