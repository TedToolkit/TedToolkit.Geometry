// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays cad-geom/src/plate_layout_tests.rs::plane_point_and_to_local_round_trip_on_a_tilted_plane
// through meets_mean_and_lines_pass_near and checks the feature-level frame and axis gates.

using static TedToolkit.Geometry.JointPlateLayout;

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateProjectionTests
{
    private static readonly Frame3d Face = Frame3d.Identity.Translate(new(0, 0, 50));
    private static readonly Vector2d X = new(1, 0);
    private static readonly JointPlateProjection Horizontal = new(new(-5, 0), new(5, 0), X);
    private static readonly JointPlateProjection Vertical = new(new(0, -5), new(0, 5), new(0, 1));

    private static Frame3d Tilted()
    {
        if (!Frame3d.TryCreate(new(1, 2, 3), new(1, 0, 0), new(0, Math.Sqrt(.75), .5), out var plane))
            throw new InvalidOperationException("The inclined plate needs perpendicular axes.");
        return plane;
    }

    [Test]
    public async Task Should_round_trip_the_tilted_plane_with_the_same_height_above_each_station()
    {
        var plane = Tilted();
        var c = Math.Sqrt(.75);
        var q = PlatePoint(plane, new(4, 6), 0);
        var up = PlatePoint(plane, new(4, 6), 7);
        await Assert.That(q.OffsetFrom(new(5, 2 + 6 * c, 3 + 6 * .5)).Length).IsLessThan(1e-12);
        await Assert.That(plane.DropToPlane(q).DistanceTo(new(4, 6))).IsLessThan(1e-12);
        await Assert.That(up.OffsetFrom(q).Subtract(new(0, -3.5, 7 * c)).Length).IsLessThan(1e-12);
        await Assert.That(plane.DropToPlane(up).DistanceTo(new(4, 6))).IsLessThan(1e-12);
        var height = up.OffsetFrom(plane.Origin).Dot(plane.XAxis.Cross(plane.YAxis));
        await Assert.That(Math.Abs(height - 7)).IsLessThan(1e-12);
        await Assert.That(double.IsNaN(PlatePoint(plane, new(double.NaN, 0), 0).X)).IsTrue();
        await Assert.That(double.IsNaN(PlatePoint(Face, default, double.NaN).Z)).IsTrue();
        await Assert.That(Lift(Face, 10).Origin).IsEqualTo(new Point3d(0, 0, 60));
    }

    [Test]
    public async Task Should_check_the_raw_axes_before_normalization_and_keep_the_original_cross_product()
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var plane = Tilted();
        await Assert.That(IsOrthonormalPlane(plane.Origin, plane.XAxis, plane.YAxis)).IsTrue();
        await Assert.That(IsOrthonormalPlane(Face.Origin, x, y)).IsTrue();
        await Assert.That(IsOrthonormalPlane(Face.Origin, x, x)).IsFalse();
        await Assert.That(IsOrthonormalPlane(Face.Origin, new(2, 0, 0), y)).IsFalse();
        await Assert.That(IsOrthonormalPlane(new(double.NaN, 0, 0), x, y)).IsFalse();
        await Assert.That(IsOrthonormalPlane(Face.Origin, default, y)).IsFalse();
        await Assert.That(IsOrthonormalPlane(Face.Origin, x, new(1e-12, 1, 0))).IsTrue();
        await Assert.That(IsOrthonormalPlane(Face.Origin, x, new(Math.BitIncrement(1e-12), 1, 0))).IsFalse();
        await Assert.That(IsOrthonormalPlane(Face.Origin, new(1, 0, double.PositiveInfinity), y)).IsFalse();

        // The frame reader retains authored axes. The plate normal is X × Y,
        // without the normalization performed by Frame3d.ZAxis.
        var scale = 1 + 5e-13;
        var raw = Frame3d.FromRowVectorMatrix([1, 0, 0, 0, 0, scale, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
        await Assert.That(IsOrthonormalPlane(raw.Origin, raw.XAxis, raw.YAxis)).IsTrue();
        await Assert.That(PlatePoint(raw, new(4, 6), 7)).IsEqualTo(new Point3d(4, 6 * scale, 7 * scale));
        await Assert.That(Lift(raw, 7).Origin.Z).IsEqualTo(7 * scale);
        await Assert.That(GetMemberTransform(raw, X).Transform(new Point3d(0, 1, 1)))
            .IsEqualTo(new Point3d(0, scale, scale));
        var skew = Frame3d.FromRowVectorMatrix([1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
        await Assert.That(() => Lift(skew, 1)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_both_projected_ends_and_the_normalized_direction_independent_of_the_height()
    {
        var ok = TryProjectLine(Face, new(default, new(300, 300, 0)), 1e-6, out var flat, out var reason);
        await Assert.That(ok).IsTrue();
        await Assert.That(reason).IsNull();
        await Assert.That(flat.Start).IsEqualTo(default(Vector2d));
        await Assert.That(flat.End).IsEqualTo(new Vector2d(300, 300));
        var c = 1 / Math.Sqrt(2);
        await Assert.That((flat.Direction - new Vector2d(c, c)).Length).IsLessThan(1e-15);

        var tilt = Tilted();
        var a = PlatePoint(tilt, new(-3, 1), 0);
        var b = PlatePoint(tilt, new(5, 1), 0);
        var accepted = TryProjectLine(tilt, new(a, b), 1e-6, out var side, out _);
        await Assert.That(accepted).IsTrue();
        await Assert.That((side.Start - new Vector2d(-3, 1)).Length).IsLessThan(1e-12);
        await Assert.That((side.End - new Vector2d(5, 1)).Length).IsLessThan(1e-12);
        await Assert.That((side.Direction - X).Length).IsLessThan(1e-15);
    }

    [Test]
    public async Task Should_report_length_before_slope_and_compare_rise_to_the_supplied_flatness_inclusively()
    {
        var dot = new Point3d(1, 2, 3);
        var nan = new Point3d(double.NaN, 0, 0);
        await Expect(new(dot, dot), JointPlateProjectionRefusal.NoLength);
        await Expect(new(nan, dot), JointPlateProjectionRefusal.NoLength);
        await Expect(new(dot, new(double.PositiveInfinity, 0, 0)), JointPlateProjectionRefusal.NoLength);
        await Expect(new(default, new(1e200, 0, 0)), JointPlateProjectionRefusal.NoLength);
        await Expect(new(default, new(0, 0, 10)), JointPlateProjectionRefusal.NotParallel);
        await Expect(new(default, new(300, 0, 1)), JointPlateProjectionRefusal.NotParallel);

        var rise = new LineSegment3d(default, new(3, 0, -4));
        await Expect(rise, JointPlateProjectionRefusal.NotParallel, Math.BitDecrement(.8));
        var atLimit = TryProjectLine(Face, rise, .8, out var projected, out _);
        await Assert.That(atLimit).IsTrue();
        await Assert.That(projected.Direction).IsEqualTo(X);
        // The raw helper tests the slope directly. At flat=1 a vertical
        // segment passes that test but has no in-plane direction.
        var vertical = TryProjectLine(Face, new(default, new(0, 0, 10)), 1, out var axis, out _);
        await Assert.That(vertical).IsTrue();
        await Assert.That(double.IsNaN(axis.Direction.X) && double.IsNaN(axis.Direction.Y)).IsTrue();
        await Assert.That(TryLocateAtOrigin(axis, .5, out _, out _)).IsFalse();
        await Assert.That(() => GetMemberAxes(Face, rise)).Throws<ArgumentException>();

        static async Task Expect(LineSegment3d line, JointPlateProjectionRefusal expected, double flat = 1e-6)
        {
            var success = TryProjectLine(Face, line, flat, out _, out var refusal);
            await Assert.That(success).IsFalse();
            await Assert.That(refusal).IsEqualTo((JointPlateProjectionRefusal?)expected);
        }
    }

    [Test]
    public async Task Should_distinguish_the_kernel_clock_from_the_bounded_member_recipe()
    {
        var distant = new LineSegment3d(default, new(1e6 + 1, 0, 0));
        var ok = TryProjectLine(Face, distant, 1e-6, out var line, out _);
        await Assert.That(ok).IsTrue();
        await Assert.That(line.End.X).IsEqualTo(1e6 + 1);
        await Assert.That(() => GetMemberAxes(Face, distant)).Throws<ArgumentException>();
        await Assert.That(() => GetJointFrame(Face, [distant, new(default, new(0, 5, 0))])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_prefer_a_crossing_then_the_start_then_the_reversed_end_and_refuse_nonfinite_data()
    {
        await Check(-5, 5, X, true);
        await Check(.2, 5, X, false);
        await Check(-5, -.2, -X, false);
        await Check(-.3, 5, X, false);
        await Check(-.5, 5, X, false);
        await Check(-5, .5, -X, false);
        await Check(-.25, .25, X, false);
        var beside = new JointPlateProjection(new(-5, 1), new(5, 1), X);
        await Assert.That(TryLocateAtOrigin(beside, .5, out _, out _)).IsFalse();
        await Assert.That(TryLocateAtOrigin(new(new(1, 0), new(5, 0), X), .5, out _, out _)).IsFalse();
        var nan = new Vector2d(double.NaN, 0);
        await Assert.That(TryLocateAtOrigin(new(nan, new(5, 0), X), .5, out _, out _)).IsFalse();
        await Assert.That(TryLocateAtOrigin(new(default, nan, X), .5, out _, out _)).IsFalse();
        await Assert.That(TryLocateAtOrigin(Horizontal with { Direction = nan }, .5, out _, out _)).IsFalse();
        await Assert.That(TryLocateAtOrigin(Vertical, double.NaN, out _, out _)).IsFalse();

        static async Task Check(double start, double end, Vector2d expected, bool through)
        {
            var line = new JointPlateProjection(new(start, 0), new(end, 0), X);
            var found = TryLocateAtOrigin(line, .5, out var direction, out var crossing);
            await Assert.That(found).IsTrue();
            await Assert.That(direction).IsEqualTo(expected);
            await Assert.That(crossing).IsEqualTo(through);
        }
    }

    [Test]
    public async Task Should_map_the_member_left_and_normal_axes_and_retain_invalid_raw_transform_entries()
    {
        var c = 1 / Math.Sqrt(2);
        var transform = GetMemberTransform(Face, new(c, c));
        var tip = transform.Transform(new Point3d(300 * c, 300 * c, 50));
        var left = transform.Transform(new Point3d(-c, c, 51));
        await Assert.That(tip.OffsetFrom(new(300, 0, 0)).Length).IsLessThan(1e-9);
        await Assert.That(left.OffsetFrom(new(0, 1, 1)).Length).IsLessThan(1e-12);
        var invalid = GetMemberTransform(Face, new(double.NaN, 0));
        await Assert.That(double.IsNaN(invalid.XAxis.X)).IsTrue();
    }

    [Test]
    public async Task Should_average_only_nonparallel_intersections_before_testing_each_line_against_the_mean()
    {
        var d = 1 / Math.Sqrt(2);
        var slope = new JointPlateProjection(new(3, 0), new(0, 3), new(-d, d));
        var meets = TryMeanIntersection([Horizontal, Vertical], out var origin);
        await Assert.That(meets).IsTrue();
        await Assert.That(origin).IsEqualTo(default(Vector2d));
        var closed = TryMeanIntersection([Horizontal, Vertical, slope], out var mean);
        await Assert.That(closed).IsTrue();
        await Assert.That((mean - new Vector2d(1, 1)).Length).IsLessThan(1e-12);
        await Assert.That(AllLinesPassNear([Horizontal, Vertical], new(.3, -.4), .5)).IsTrue();
        await Assert.That(AllLinesPassNear([Horizontal, Vertical], new(.6, 0), .5)).IsFalse();
        await Assert.That(AllLinesPassNear([Horizontal, Vertical, slope], mean, .5)).IsFalse();
        var above = new JointPlateProjection(new(-5, 1), new(5, 1), X);
        await Assert.That(TryMeanIntersection([Horizontal, above], out _)).IsFalse();
        await Assert.That(TryMeanIntersection([], out _)).IsFalse();
        await Assert.That(AllLinesPassNear([Horizontal], new(double.NaN, 0), .5)).IsFalse();
        await Assert.That(AllLinesPassNear([], new(double.NaN, 0), .5)).IsTrue();

        var triangle = new LineSegment3d(new(3, 0, 0), new(0, 3, 0));
        await Assert.That(() => GetJointFrame(Face,
            [new(new(-5, 0, 0), new(5, 0, 0)), new(new(0, -5, 0), new(0, 5, 0)), triangle])).Throws<ArgumentException>();
    }
}
