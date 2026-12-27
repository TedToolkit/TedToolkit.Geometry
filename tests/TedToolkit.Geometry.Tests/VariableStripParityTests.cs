// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Geometry witnesses from kernel-solidcore/src/surface_extend.rs for law strips.

namespace TedToolkit.Geometry.Tests;

internal sealed class VariableStripParityTests
{
    // a_law_extension_off_a_cylinder and a_law_extension_up_to_a_target_short_of_a_fold_or_far_out.
    [Test]
    public async Task Should_map_the_quarter_cylinder_rational_rim_to_a_cone_and_refuse_the_axis_crossing()
    {
        var wall = Quarter(10, 20, 0);
        var size = Math.Sqrt(600);
        var cone = wall.CreateExtensionStrip(SurfaceBoundarySides.MaximumV, 5, Math.PI / 6, size);
        await Assert.That(cone.DegreeU).IsEqualTo(2);
        await Assert.That(cone.DegreeV).IsEqualTo(1);
        await Assert.That(cone.Weights.SequenceEqual(wall.Weights)).IsTrue();
        await Assert.That(cone.KnotsU.SequenceEqual(wall.KnotsU)).IsTrue();
        await Assert.That(cone.KnotsV.SequenceEqual(new double[] { 0, 0, 1, 1 })).IsTrue();
        var height = 20 + 5 * Math.Cos(Math.PI / 6);
        await Near(cone.Evaluate(2, 1), new(12.5, 0, height));
        await Near(cone.Evaluate(6, 1), new(0, 12.5, height));
        var inward = wall.CreateExtensionStrip(SurfaceBoundarySides.MaximumV, 4, -Math.PI / 3, size);
        var radius = 10 - 2 * Math.Sqrt(3);
        for (var i = 0; i <= 64; i++)
        {
            var t = 2 + 4d * i / 64;
            var basePoint = wall.Evaluate(t, 9);
            await Near(cone.Evaluate(t, 0), basePoint);
            await Near(cone.Evaluate(t, 1), new(1.25 * basePoint.X, 1.25 * basePoint.Y, height));
            await Near(inward.Evaluate(t, 1), new(radius * basePoint.X / 10, radius * basePoint.Y / 10, 22));
        }
        foreach (var length in new[] { 10 / Math.Sin(Math.PI / 3), 12d })
            await Assert.That(() => wall.CreateExtensionStrip(SurfaceBoundarySides.MaximumV, length, -Math.PI / 3, size))
                .Throws<ArithmeticException>();
    }

    // a_law_extension_of_a_trimmed_curved_edge. The lifted cut is the full
    // upper side of this rational patch, with no closest-parameter inversion.
    [Test]
    public async Task Should_refine_the_sloping_rim_and_certify_the_sixty_five_native_stations()
    {
        var wall = Quarter(12, 15, 5);
        var size = Math.Sqrt(513);
        var strip = wall.CreateExtensionStrip(SurfaceBoundarySides.MaximumV, 3, 0, size);
        await Assert.That(strip.ControlPointCountU).IsGreaterThan(3);
        await Assert.That(strip.DegreeU).IsEqualTo(2);
        await Assert.That(strip.DomainU).IsEqualTo((2d, 6d));
        await Assert.That(strip.DomainV).IsEqualTo((0d, 1d));
        await Near(strip.Evaluate(2, 1), new(12, 15d / 13, 15 + 36d / 13));
        await Near(strip.Evaluate(6, 1), new(0, 12, 13));
        var worst = 0d;
        for (var i = 0; i <= 64; i++)
        {
            var t = 2 + 4d * i / 64;
            var p = wall.Evaluate(t, 9);
            var x = p.X / 12;
            var y = p.Y / 12;
            var step = 3 / Math.Sqrt(144 + 25 * x * x);
            var want = new Point3d(p.X - 5 * x * y * step, p.Y + 5 * x * x * step, p.Z + 12 * step);
            await Near(strip.Evaluate(t, 0), p);
            var actual = strip.Evaluate(t, 1);
            var middle = strip.Evaluate(t, .5);
            await Near(middle, new((p.X + actual.X) * .5, (p.Y + actual.Y) * .5, (p.Z + actual.Z) * .5));
            worst = Math.Max(worst, actual.OffsetFrom(want).Length);
        }
        await Assert.That(worst).IsLessThan(RuledStripGeometry.GetFarEdgeTolerance(size, 3));
        await Assert.That(worst).IsGreaterThan(1e-10);
    }

    [Test]
    public async Task Should_elevate_a_line_before_fitting_and_follow_the_active_parameter_after_axis_exchange()
    {
        // S(t,v)=(4t,v,tv). At v=0 the normal (0,-t,1) rotates
        // along the straight edge. Reversing the chart normal reverses the signed angle.
        var sheet = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(4, 0, 0), new(4, 1, 1)],
            [-5, -5, 3, 3], [0, 0, 1, 1]);
        var swapped = sheet.SwapUV();
        var strip = sheet.CreateExtensionStrip(SurfaceBoundarySides.MinimumV, 2, Math.PI / 2, 5);
        var other = swapped.CreateExtensionStrip(SurfaceBoundarySides.MinimumU, 2, -Math.PI / 2, 5);
        await Assert.That(strip.DegreeU).IsEqualTo(3);
        await Assert.That(other.DomainU).IsEqualTo((-5d, 3d));
        for (var i = 0; i <= 64; i++)
        {
            var f = i / 64d;
            var t = -5 + 8 * f;
            var rise = 2 / Math.Sqrt(1 + f * f);
            var wanted = new Point3d(4 * f, -f * rise, rise);
            var actual = strip.Evaluate(t, 1);
            await Assert.That(actual.OffsetFrom(wanted).Length).IsLessThan(7e-5);
            await Near(other.Evaluate(t, 1), actual);
            await Near(strip.Evaluate(t, 0), new(4 * f, 0, 0));
        }
    }

    [Test]
    public async Task Should_preserve_the_translated_branch_for_all_sides_and_the_full_rim_clock()
    {
        var wall = Quarter(10, 20, 0);
        foreach (var side in new[] { SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MaximumU,
                     SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV })
        {
            var shifted = wall.CreateTranslatedExtensionStrip(side, 5, 0, 25);
            var general = wall.CreateExtensionStrip(side, 5, 0, 25);
            await Assert.That(general.ControlPoints.SequenceEqual(shifted.ControlPoints)).IsTrue();
            await Assert.That(general.Weights.SequenceEqual(shifted.Weights)).IsTrue();
        }

        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20);
        var loop = cylinder.GetFace(new(0)).NurbsForm;
        var ring = loop.CreateExtensionStrip(SurfaceBoundarySides.MaximumV, 5, Math.PI / 6, 30);
        await Assert.That(ring.KnotsU.SequenceEqual(loop.KnotsU)).IsTrue();
        await Near(ring.Evaluate(ring.DomainU.Start, 1), ring.Evaluate(ring.DomainU.End, 1));
        var (a, ta, _) = ring.EvaluateWithDerivatives(ring.DomainU.Start, 1);
        var (b, tb, _) = ring.EvaluateWithDerivatives(ring.DomainU.End, 1);
        await Assert.That(ta.Dot(tb)).IsGreaterThan(0);
        await Assert.That(a.X).IsEqualTo(12.5).Within(1e-9);
        await Assert.That(b.Z).IsEqualTo(20 + 5 * Math.Cos(Math.PI / 6)).Within(1e-9);
    }

    [Test]
    public async Task Should_refuse_a_singular_frame_an_invalid_angle_or_a_cancelled_construction()
    {
        var surface = Quarter(10, 20, 0);
        await Assert.That(() => surface.CreateExtensionStrip(SurfaceBoundarySides.MinimumV, 2, Math.PI / 2 + 2e-12, 5))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.CreateExtensionStrip(SurfaceBoundarySides.MaximumU, 1e6, 0, 5))
            .Throws<ArgumentOutOfRangeException>();
        var line = new BSplineSurface(1, 1, [default, default, new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(() => line.CreateExtensionStrip(SurfaceBoundarySides.MinimumU, 1, 0, 5))
            .Throws<NotSupportedException>();
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => surface.CreateExtensionStrip(SurfaceBoundarySides.MaximumV, 5, 0, 5, cancelled.Token))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface Quarter(double radius, double height, double drop)
    {
        var w = Math.Sqrt(.5);
        return new(2, 1,
            [new(radius, 0, 0), new(radius, 0, height), new(radius, radius, 0), new(radius, radius, height - drop),
                new(0, radius, 0), new(0, radius, height - drop)],
            [2, 2, 2, 6, 6, 6], [-1, -1, 9, 9], [1, 1, w, w, 1, 1]);
    }

    private static async Task Near(Point3d actual, Point3d expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-9);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-9);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-9);
    }
}
