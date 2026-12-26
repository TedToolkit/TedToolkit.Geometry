// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays surface/ruled_strip.rs::the_ruling_angle_is_measured_from_the_normal and the strip
// geometry of kernel-solidcore/src/surface_extend.rs. The host also sews the resulting faces.

using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class PerpendicularStripParityTests
{
    private static readonly double[] Linear = [0, 0, 1, 1];

    [Test]
    public async Task Should_snap_only_the_rounding_band_on_both_sides_of_a_right_angle()
    {
        const double limit = Math.PI / 2;
        const double last = limit + 1e-12;
        await Assert.That(RuledStripGeometry.GetRulingAngle(RuledStripGeometry.AngleLimit) ?? double.NaN).IsEqualTo(0d);
        await Assert.That(RuledStripGeometry.GetRulingAngle(limit - 1e-13) ?? double.NaN).IsEqualTo(limit - (limit - 1e-13));
        foreach (var input in new[] { limit, limit + 1e-15, last })
        {
            await Assert.That(RuledStripOperations.GetRulingAngle(input) ?? double.NaN).IsEqualTo(0d);
            await Assert.That(RuledStripOperations.GetRulingAngle(-input) ?? double.NaN).IsEqualTo(Math.PI);
        }
        foreach (var input in new[] { Math.BitIncrement(last), limit + 1e-6, 2, double.PositiveInfinity, double.NaN })
        {
            await Assert.That(RuledStripGeometry.GetRulingAngle(input)).IsNull();
            await Assert.That(RuledStripOperations.GetRulingAngle(-input)).IsNull();
        }
    }

    // a_law_extension_on_a_plane_at_30_degrees and law_extensions_refused.
    [Test]
    public async Task Should_translate_the_square_side_from_the_tangent_through_both_perpendiculars()
    {
        var sheet = Square();
        var size = Math.Sqrt(200);
        foreach (var degrees in new[] { -90, -30, 0, 30, 89, 90 })
        {
            var angle = degrees * (Math.PI / 180);
            var strip = sheet.CreateTranslatedExtensionStrip(SurfaceBoundarySides.MaximumU, 5, angle, size);
            var far = strip.Evaluate(.5, 1);
            await AssertNear(far, new(10 + 5 * Math.Cos(angle), 5, 5 * Math.Sin(angle)));
            await AssertNear(strip.Evaluate(.5, 0), new(10, 5, 0));
            var (_, du, dv) = strip.EvaluateWithDerivatives(.5, .5);
            await Assert.That(du.Cross(dv).Length).IsEqualTo(50d).Within(1e-9);
        }
        foreach (var degrees in new[] { 120d, -91d, double.NaN, double.PositiveInfinity })
            await Assert.That(() => sheet.CreateTranslatedExtensionStrip(SurfaceBoundarySides.MaximumU,
                5, degrees * (Math.PI / 180), size)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_run_outward_across_every_side_with_the_natural_normal()
    {
        var sheet = Square();
        foreach (var (side, point) in new (SurfaceBoundarySides Side, Point3d Point)[]
        {
            (SurfaceBoundarySides.MinimumU, new(-4, 5, 0)),
            (SurfaceBoundarySides.MaximumU, new(14, 5, 0)),
            (SurfaceBoundarySides.MinimumV, new(5, -4, 0)),
            (SurfaceBoundarySides.MaximumV, new(5, 14, 0)),
        })
        {
            var strip = sheet.CreateTranslatedExtensionStrip(side, 4, 0, Math.Sqrt(200));
            await AssertNear(strip.Evaluate(.5, 1), point);
        }
    }

    // a_tangent_extension_of_the_issues_strip_runs_off_flat_at_every_distance.
    [Test]
    public async Task Should_run_off_the_quarter_cylinder_without_curling_back()
    {
        var patch = Cylinder();
        var size = Math.Sqrt(600);
        foreach (var distance in new[] { 15d, 26d, 30d, 40d })
        {
            var strip = patch.CreateTranslatedExtensionStrip(SurfaceBoundarySides.MaximumU, distance, 0, size);
            await AssertNear(strip.Evaluate(0, 1), new(-distance, 10, 0));
            await AssertNear(strip.Evaluate(.5, .5), new(-distance * .5, 10, 10));
            await AssertNear(strip.Evaluate(1, 1), new(-distance, 10, 20));
            var (_, du, dv) = strip.EvaluateWithDerivatives(.5, .5);
            await Assert.That(du.Cross(dv).Length).IsEqualTo(20 * distance).Within(1e-6);
        }

        var rim = patch.CreateTranslatedExtensionStrip(SurfaceBoundarySides.MaximumV, 5, 0, size);
        await AssertNear(rim.Evaluate(.5, 1), new(Math.Sqrt(50), Math.Sqrt(50), 25));
        await Assert.That(() => patch.CreateTranslatedExtensionStrip(SurfaceBoundarySides.MaximumV, 5, Math.PI / 6, size))
            .Throws<NotSupportedException>();
    }

    // tangent_runs_off_flat_where_the_surface_bends_only_past_the_edge.
    [Test]
    public async Task Should_detect_the_cubic_run_even_at_its_inflection()
    {
        // Right half of the pinned profile, z = 0.375 x + x³ / 800.
        var sheet = new BSplineSurface(3, 1,
            [default, new(0, 10, 0), new(10d / 3, 0, 1.25), new(10d / 3, 10, 1.25),
             new(20d / 3, 0, 2.5), new(20d / 3, 10, 2.5), new(10, 0, 5), new(10, 10, 5)],
            [0, 0, 0, 0, 1, 1, 1, 1], Linear);
        await Assert.That(sheet.IsStraightAcross(0, .5, new(0, 1, 0), 1e-5)).IsFalse();
        var strip = sheet.CreateTranslatedExtensionStrip(SurfaceBoundarySides.MinimumU, 5, 0, 15);
        var run = 5 / Math.Sqrt(1.140625);
        await AssertNear(strip.Evaluate(.5, 1), new(-run, 5, -.375 * run));
    }

    [Test]
    public async Task Should_apply_the_single_span_and_tilt_tests_in_v_first_order()
    {
        var square = Square();
        var along = new Vector3d(3, 4, 0);
        await Assert.That(square.IsStraightAcross(.5, .5, along, .8)).IsTrue();
        await Assert.That(square.IsStraightAcross(.5, .5, along, Math.BitDecrement(.8))).IsFalse();
        await Assert.That(square.IsStraightAcross(.5, .5, new(0, 1, 0), 0)).IsFalse();
        await Assert.That(square.IsStraightAcross(.5, .5, new(1e-9, 0, 0), 0)).IsFalse();
        await Assert.That(square.IsStraightAcross(.5, .5, new(double.NaN, 0, 0), 0)).IsFalse();
        var quarter = Cylinder();
        await Assert.That(quarter.IsStraightAcross(.5, 1, new(-1, 1, 0), 0)).IsTrue();
        await Assert.That(quarter.IsStraightAcross(1, .5, new(0, 0, 1), 1e-5)).IsFalse();
        var transposed = quarter.SwapUV();
        // At this interior station the exchanged ruling evaluates exactly along Z.
        var (_, alongColumn, _) = transposed.EvaluateWithDerivatives(.25, .5);
        await Assert.That(alongColumn.X).IsEqualTo(0d);
        await Assert.That(alongColumn.Y).IsEqualTo(0d);
        await Assert.That(transposed.IsStraightAcross(.25, .5, new(-1, 1, 0), 0)).IsTrue();

        // At the last U station the rational basis sums in the other order.
        // The tiny X residual survives normalization. A direction with a
        // component along X is therefore refused at zero tilt.
        var (_, atEnd, _) = transposed.EvaluateWithDerivatives(1, .5);
        await Assert.That(Math.Abs(atEnd.X)).IsGreaterThan(0d);
        await Assert.That(atEnd.Y).IsEqualTo(0d);
        await Assert.That(transposed.IsStraightAcross(1, .5, new(-1, 1, 0), 0)).IsFalse();
        await Assert.That(transposed.IsStraightAcross(1, .5, new(0, 1, 0), 0)).IsTrue();

        var twoSpans = new BSplineSurface(2, 1, [
            default, new(0, 0, 1), new(0, 0, 2), new(1, 0, 0), new(1, 0, 1), new(1, 0, 2),
            new(1, 1, 0), new(1, 1, 1), new(1, 1, 2)], [0, 0, 0, 1, 1, 1], [0, 0, .5, 1, 1]);
        await Assert.That(twoSpans.IsStraightAcross(.5, .5, new(1, 1, 0), 0)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_an_unreadable_frame_or_an_invalid_ruling_length()
    {
        var collapsed = new BSplineSurface(1, 1, [default, default, new(10, 0, 0), new(10, 10, 0)], Linear, Linear);
        await Assert.That(() => collapsed.CreateTranslatedExtensionStrip(SurfaceBoundarySides.MinimumU, 5, 0, 15))
            .Throws<NotSupportedException>();
        var square = Square();
        foreach (var length in new[] { 0d, -1, 1e6, double.PositiveInfinity, double.NaN })
            await Assert.That(() => square.CreateTranslatedExtensionStrip(SurfaceBoundarySides.MaximumU, length, 0, 15))
                .Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineSurface Square() => new(1, 1,
        [default, new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], Linear, Linear);

    private static BSplineSurface Cylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(10, 0, 0), new(10, 0, 20), new(10, 10, 0), new(10, 10, 20),
            new(0, 10, 0), new(0, 10, 20)], [0, 0, 0, 1, 1, 1], Linear, [1, 1, w, w, 1, 1]);
    }

    private static async Task AssertNear(Point3d actual, Point3d expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-9);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-9);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-9);
    }
}
