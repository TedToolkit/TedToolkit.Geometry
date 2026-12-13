// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the measured plane_section cases in blend/fillet_exact/rational.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundSpineSectionTests
{
    [Test]
    public async Task Should_report_the_measured_shape_of_each_unusable_section()
    {
        var x = new Vector3d(1, 0, 0);
        var z = new Vector3d(0, 0, 1);
        var sphere = new SphereSurface3d(default, 4);
        var cylinder = new CylinderSurface3d(default, 4);
        var cone = new ConeSurface3d(default, 0, Math.PI / 4);
        var sheet = new PlanarSurface3d(default, x, new(0, 1, 0));
        foreach (var (support, plane, reason, scale, discriminant, centered) in new
            (ISurface3d, Plane3d, RoundSectionRefusal, double, double?, double?)[]
        {
            (sphere, new(new(0, 0, 10), z), RoundSectionRefusal.Empty, 1, null, 84),
            (cylinder, new(new(10, 0, 0), x), RoundSectionRefusal.Empty, 1, -336, null),
            (cylinder, new(default, x), RoundSectionRefusal.Lines, 1, 64, null),
            (cylinder, new(new(4, 0, 0), x), RoundSectionRefusal.Lines, 1, 0, null),
            (sphere, new(new(0, 0, 4), z), RoundSectionRefusal.Point, 1, null, 0),
            (sheet, new(default, z), RoundSectionRefusal.NoQuadraticForm, 0, null, null),
            (cone, new(default, x), RoundSectionRefusal.Lines, Math.Pow(Math.Cos(Math.PI / 4), 2), null, 0),
        })
        {
            await Assert.That(ExactRoundBuilder.TryGetSpineSection(plane, support, out var curve, out var failure)).IsFalse();
            await Assert.That(curve).IsNull();
            await Assert.That(failure).IsEqualTo(new RoundSectionFailure(reason, scale, discriminant, centered));
        }
    }

    [Test]
    public async Task Should_refuse_a_normal_below_the_native_unitization_threshold()
    {
        var sphere = new SphereSurface3d(default, 4);
        await Assert.That(ExactRoundBuilder.TryGetSpineSection(new(default, new(0, 0, 1e-15)), sphere,
            out var curve, out var failure)).IsFalse();
        await Assert.That(curve).IsNull();
        await Assert.That(failure).IsNull();
        await Assert.That(ExactRoundBuilder.TryGetSpineSection(new(default, new(0, 0, 1e-12)), sphere,
            out curve, out failure)).IsTrue();
        await Assert.That(curve is Ellipse3d).IsTrue();
        await Assert.That(failure).IsNull();
    }

    [Test]
    [Arguments(-26)]
    [Arguments(-44)]
    public async Task Should_keep_a_generator_parallel_parabola_when_the_cutting_plane_slides(int exponent)
    {
        var cone = new ConeSurface3d(default, 0, Math.PI / 4);
        var near = Math.ScaleB(1d, exponent);
        foreach (var slide in new[] { 0d, 65536d })
        {
            var plane = new Plane3d(new(near, slide, near), new(1, 0, 1));
            await Assert.That(ExactRoundBuilder.TryGetSpineSection(plane, cone, out var curve, out var failure)).IsTrue();
            await Assert.That(failure).IsNull();
            await Assert.That(curve is Parabola3d).IsTrue();
            var parabola = (Parabola3d)curve!;
            var positive = parabola.Evaluate(1);
            await Assert.That(positive.Y < 0 && positive.X < near && positive.Z > near).IsTrue();
            await Assert.That(parabola.Frame.Origin.OffsetFrom(new(near, 0, near)).Length / near).IsLessThan(1e-12);
            foreach (var t in new[] { -3d, 0d, .5, 2d })
            {
                var p = parabola.Evaluate(t);
                await Assert.That(Math.Abs(p.X + p.Z - 2 * near) / near).IsLessThan(1e-12);
                await Assert.That(Math.Abs(double.Hypot(p.X, p.Y) - Math.Abs(p.Z)) / near).IsLessThan(1e-12);
            }
        }
    }

    [Test]
    public async Task Should_place_regular_ellipse_and_hyperbola_sections_on_both_supports()
    {
        var cylinder = new CylinderSurface3d(default, 4);
        await Assert.That(ExactRoundBuilder.TryGetSpineSection(new(default, new(0, 3, 4)), cylinder,
            out var ellipse, out var failure)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(ellipse is Ellipse3d).IsTrue();
        var cone = new ConeSurface3d(default, 0, Math.PI / 4);
        await Assert.That(ExactRoundBuilder.TryGetSpineSection(new(new(2, 0, 0), new(1, 0, 0)), cone,
            out var hyperbola, out failure)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(hyperbola is Hyperbola3d).IsTrue();
        var vertex = ((Hyperbola3d)hyperbola!).EvaluateJet(0);
        await Assert.That(vertex.Position.OffsetFrom(new(2, 0, -2)).Length).IsLessThan(1e-12);
        await Assert.That(vertex.FirstDerivative.Subtract(new(0, -2, 0)).Length).IsLessThan(1e-12);
        foreach (var t in new[] { -1d, -.1, 0d, .5, 1d })
        {
            var a = ((Ellipse3d)ellipse!).Evaluate(t);
            await Assert.That(Math.Abs(double.Hypot(a.X, a.Y) - 4)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(3 * a.Y + 4 * a.Z)).IsLessThan(1e-12);
            var b = ((Hyperbola3d)hyperbola!).Evaluate(t);
            await Assert.That(Math.Abs(b.X - 2)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(double.Hypot(b.X, b.Y) - Math.Abs(b.Z))).IsLessThan(1e-12);
        }
    }
}
