// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Direct corner witnesses from cad-geom/src/plate_layout_tests.rs:49..107.

using static TedToolkit.Geometry.JointPlateLayout;

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateCornerPrimitiveTests
{
    // collinear_corners_have_no_circle, circle_fit_of_four_points_on_a_circle.
    [Test]
    public async Task Should_refuse_the_shifted_collinear_cloud_and_fit_four_cardinal_corners_exactly()
    {
        var u = new Vector2d(.5, Math.Sqrt(.75));
        var p = new Point2d(12.5, -40);
        var line = FitPlateCircle([p.Along(u, -260), p, p.Along(u, 260)], out _, out _, out _);
        var fit = FitPlateCircle([new(10, 0), new(0, 10), new(-10, 0), new(0, -10)],
            out var center, out var radius, out var deviation);
        var empty = FitPlateCircle([], out _, out _, out _);
        var invalid = FitPlateCircle([new(double.NaN, double.NaN), new(1, 0), new(0, 1)], out _, out _, out _);
        await Assert.That(line).IsFalse();
        await Assert.That(fit).IsTrue();
        await Assert.That(center).IsEqualTo(default(Point2d));
        await Assert.That(radius).IsEqualTo(10d);
        await Assert.That(deviation).IsEqualTo(0d);
        await Assert.That(empty).IsFalse();
        await Assert.That(invalid).IsFalse();
    }

    // meet_of_two_lines. The plate uses an absolute cross-product cutoff for
    // unit member directions; the generic Line2d query scales its tolerance.
    [Test]
    public async Task Should_distinguish_perpendicular_opposite_and_missing_member_directions()
    {
        Point2d? Meet(Vector2d u, Vector2d v) => PlateLinesMeet(default, u, new(5, -3), v);

        var x = new Vector2d(1, 0);
        var y = new Vector2d(0, 1);
        await Assert.That(Meet(x, y)).IsEqualTo((Point2d?)new Point2d(5, 0));
        await Assert.That(Meet(x, -x)).IsNull();
        await Assert.That(Meet(new(double.NaN, double.NaN), y)).IsNull();
        await Assert.That(Meet(default, y)).IsNull();
        await Assert.That(PlateLinesMeet(default, x, new(1, 0), new(1, 1e-9))).IsEqualTo((Point2d?)new Point2d(1, 0));
        await Assert.That(PlateLinesMeet(default, x, new(1, 0), new(1, Math.BitDecrement(1e-9)))).IsNull();
    }

    // angle_about_a_centre. Signed zero selects the side of the atan2 cut.
    [Test]
    public async Task Should_preserve_the_signed_axis_before_the_outline_wraps_angles()
    {
        var center = new Point2d(1, 1);
        await Assert.That(PlateAngleAbout(center, new(1, 3))).IsEqualTo(Math.PI / 2);
        await Assert.That(PlateAngleAbout(center, new(-1, 1))).IsEqualTo(Math.PI);
        await Assert.That(double.IsNaN(PlateAngleAbout(new(double.NaN, double.NaN), new(1, 0)))).IsTrue();
        var below = Math.CopySign(0d, -1);
        await Assert.That(PlateAngleAbout(default, new(-1, below))).IsEqualTo(-Math.PI);
        await Assert.That(BitConverter.DoubleToInt64Bits(PlateAngleAbout(default, new(1, below)))).IsEqualTo(long.MinValue);
    }

    // onto_circle_radially_and_along_a_direction.
    [Test]
    public async Task Should_snap_radially_or_take_the_nearest_real_crossing_along_the_member()
    {
        var center = default(Point2d);
        var x = new Vector2d(1, 0);
        var p = OntoPlateCircle(center, 10, new(3, 4), null) ?? throw new InvalidOperationException("Missing radial hit.");
        await Assert.That(p.DistanceTo(new(6, 8))).IsLessThan(1e-12);
        await Assert.That(OntoPlateCircle(center, 10, new(3, 0), x)).IsEqualTo((Point2d?)new Point2d(10, 0));
        await Assert.That(OntoPlateCircle(center, 10, new(-3, 0), x)).IsEqualTo((Point2d?)new Point2d(-10, 0));
        await Assert.That(OntoPlateCircle(center, 10, new(0, 20), x)).IsNull();
        await Assert.That(OntoPlateCircle(center, 0, new(3, 4), null)).IsEqualTo((Point2d?)center);
        await Assert.That(OntoPlateCircle(center, 10, new(3, 4), new(double.NaN, double.NaN))).IsNull();
    }

    [Test]
    public async Task Should_use_a_single_counterclockwise_turn_on_the_offset_grid_including_the_negative_axis()
    {
        // A common circle about (1,1) on four offset lines. The authored east
        // direction carries −0. The west-to-south edge crosses the atan2 cut.
        JointPlateArm[] grid =
        [
            new(new(new(0, -1), 1, 1, 0), 1),
            new(new(new(-1, 0), -1, 1, 0), 1),
            new(new(new(0, 1), -1, 1, 0), 3),
            new(new(new(1, -0d), 1, 1, 0), 3),
        ];
        var limits = new JointPlateOutlineLimits(1500, .5, Math.PI - 1e-6, Math.PI / 180);
        if (!TryCreateOutline(grid, new(true, 0, default), limits, out var result, out var refusal))
            throw new InvalidOperationException($"Unexpected outline refusal: {refusal}");
        var segments = result.Boundary.Segments;
        Point2d[] expected = [new(3, 1), new(1, 3), new(-1, 1), new(1, -1)];
        await Assert.That(result.ArcRefused).IsFalse();
        await Assert.That(segments.Length).IsEqualTo(4);
        for (var i = 0; i < segments.Length; i++)
        {
            var arc = (ProfileArc)segments[i];
            await Assert.That(arc.Center).IsEqualTo(new Point2d(1, 1));
            await Assert.That(arc.Radius).IsEqualTo(2d);
            await Assert.That(arc.Start.DistanceTo(expected[i])).IsLessThan(1e-12);
            await Assert.That(arc.End.DistanceTo(expected[(i + 1) % 4])).IsLessThan(1e-12);
            await Assert.That(arc.SweepRadians).IsEqualTo(Math.PI / 2).Within(1e-12);
        }
        await Assert.That(result.Boundary.GetSignedArea().Value).IsEqualTo(4 * Math.PI).Within(1e-10);
    }
}
