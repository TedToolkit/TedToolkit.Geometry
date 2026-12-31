// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/query/curve_surface_gap.rs::plane_gap_bound,
// plane_net_to_surface_bound and a_cancelled_kernel_stops_the_plane_shortcut.

using System.Numerics;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetExtensionPlaneWitnessParityTests
{
    private static readonly PlanarSurface3d XY = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Bounds2d Box = new(0, 0, 1, 1);

    // a_line_piece_above_a_plane_is_bounded_by_its_height and
    // the_plane_bound_needs_positive_weights_and_projections_inside_the_box.
    [Test]
    public async Task Should_prove_a_weighted_curve_only_inside_the_control_box()
    {
        const double lift = 6.8e-5;
        var net = XY.CreatePatch(new(0, 0, 2, 2));
        var rising = new BSplineCurve(1, [new(.2, .3, lift), new(.7, 1.6, lift)], [0, 0, 1, 1]);
        await Assert.That(Covers(rising, net, lift * (1 + 1e-6))).IsTrue();
        await Assert.That(Covers(rising, net, lift * .99)).IsFalse();

        foreach (var mid in new[] { .5, -.125, 2.125 })
        {
            var bow = new BSplineCurve(2, [new(.25, .5, 0), new(mid, .5, 0), new(1.75, .5, 0)],
                [0, 0, 0, 1, 1, 1], [1, .5, 1]);
            await Assert.That(Covers(bow, net, 1e-8)).IsEqualTo(mid == .5);
        }
        await Assert.That(() => CurveGapQueries.CoversBilinearGap(rising, net, 1, 0, new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_include_a_whole_short_knot_span_and_let_subdivision_tighten_the_hull()
    {
        const double tolerance = 1e-5;
        var net = XY.CreatePatch(Box);
        const double h = 1d / 128;
        var arch = new BSplineCurve(2,
            [new(.25, .5, 0), new(.25 + h / 2, .5, 1.5 * tolerance), new(.25 + h, .5, 0),
                new(.5 + h / 2, .5, 0), new(.75, .5, 0)],
            [0, 0, 0, h, h, 1, 1, 1]);

        // Only the middle control of the short span exceeds the tolerance.
        // Its quadratic Bernstein function peaks at 1/2, so the lift peaks at 3/4 tolerance.
        await Assert.That(arch.Evaluate(h / 2).Z).IsEqualTo(.75 * tolerance).Within(1e-15);
        await Assert.That(Covers(arch, net, tolerance)).IsFalse();
        var sheet = BrepPrimitives.CreateSurfaceSheet(net, tolerance: tolerance);
        await Assert.That(sheet.GetMovedSheetEdgeWitness(new(0), arch)).IsEqualTo(MovedSheetEdgeWitness.WithinTolerance);
    }

    [Test]
    public async Task Should_leave_an_interior_break_unproved_when_every_control_projects_inside()
    {
        var net = XY.CreatePatch(Box);
        var broken = BSplineCurve.FromControlNet(1,
            [new(.25, .5, 0), new(.375, .5, 0), new(.625, .5, 0), new(.75, .5, 0)], [0, 0, .5, .5, 1, 1]);
        await Assert.That(Covers(broken, net, 1e-6)).IsFalse();
        var sheet = BrepPrimitives.CreateSurfaceSheet(net, tolerance: 1e-6);
        await Assert.That(sheet.GetMovedSheetEdgeWitness(new(0), broken)).IsEqualTo(MovedSheetEdgeWitness.Unproved);
    }

    [Test]
    public async Task Should_include_the_whole_twist_of_a_bilinear_support()
    {
        const double bump = .0001;
        var net = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, bump)],
            [0, 0, 1, 1], [0, 0, 1, 1], [2, 2, 2, 2]);
        var rail = new BSplineCurve(1, [new(.25, .5, 0), new(.75, .5, 0)], [0, 0, 1, 1]);
        await Assert.That(Covers(rail, net, .99 * bump)).IsFalse();
        await Assert.That(Covers(rail, net, 1.01 * bump)).IsTrue();

        var warped = new BSplineSurface(1, 1, net.ControlPoints, net.KnotsU, net.KnotsV, [2, 2, 2, 3]);
        await Assert.That(Covers(rail, warped, 1)).IsFalse();
    }

    // a_plane_net_off_its_plane_within_the_probes_is_counted_in_the_bounds.
    [Test]
    public async Task Should_include_the_carrier_shift_even_when_the_curve_fits_the_net()
    {
        const double lift = 1e-8;
        var raised = new PlanarSurface3d(new(0, 0, lift), XY.AxisU, XY.AxisV).CreatePatch(Box);
        var rail = new BSplineCurve(1, [new(.25, .5, lift), new(.75, .5, lift)], [0, 0, 1, 1]);
        var residual = CurveGapQueries.MovedPlaneGap(XY, raised);
        await Assert.That(residual).IsGreaterThanOrEqualTo(lift);
        await Assert.That(residual).IsLessThanOrEqualTo(1.01 * lift);
        await Assert.That(Covers(rail, raised, lift / 2)).IsTrue();
        await Assert.That(Covers(rail, raised, lift / 2, residual)).IsFalse();
        await Assert.That(Covers(rail, raised, 2 * lift, residual)).IsTrue();
    }

    // a_plane_nets_distance_to_its_plane_is_enclosed_tightly.
    [Test]
    public async Task Should_enclose_corner_roundoff_on_a_large_slanted_plane()
    {
        const double a = 1_234_567;
        var plane = new PlanarSurface3d(new(0, 2.5000000000000004, .055943466315470314),
            new(-.07001563037373039, .9697429256825116, .23387276368164822),
            new(-.9579909515227577, 0, -.28679842538012873));
        var form = plane.CreatePatch(new(-a, -a, a, a));
        var bound = CurveGapQueries.MovedPlaneGap(plane, form);
        await Assert.That(bound).IsGreaterThan(0d);
        await Assert.That(bound).IsLessThan(3e-10);

        // The inputs, corners and a nonzero bound near 1e-10 are all integral
        // in units of 2^-128. Use integer products for an independent check of
        // both sides of the pin's squared-error comparison.
        const int bits = 128;
        var worst = BigInteger.Zero;
        for (var i = 0; i < 4; i++)
        {
            var corner = form.ControlPoints[i];
            var u = i < 2 ? -a : a;
            var v = (i & 1) == 0 ? -a : a;
            var x = Error(corner.X, plane.Origin.X, plane.AxisU.X, plane.AxisV.X);
            var y = Error(corner.Y, plane.Origin.Y, plane.AxisU.Y, plane.AxisV.Y);
            var z = Error(corner.Z, plane.Origin.Z, plane.AxisU.Z, plane.AxisV.Z);
            worst = BigInteger.Max(worst, x * x + y * y + z * z);

            BigInteger Error(double p, double origin, double first, double second) =>
                Units(p) - Units(origin) - (long)u * Units(first) - (long)v * Units(second);
        }

        var squared = BigInteger.Pow(Units(bound), 2);
        await Assert.That(worst <= squared).IsTrue();
        await Assert.That((squared << bits) <= worst * Units(1.000_000_002)).IsTrue();

        static BigInteger Units(double coordinate) => new(Math.ScaleB(coordinate, bits));
    }

    private static bool Covers(BSplineCurve curve, BSplineSurface support, double tolerance, double definitionGap = 0) =>
        CurveGapQueries.CoversBilinearGap(curve, support, tolerance, definitionGap, default);
}
