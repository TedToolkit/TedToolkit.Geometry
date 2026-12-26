// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native surface/surface/p6.rs and p7.rs closed memo query key.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class SurfaceClosureMemoParityTests
{
    [Test]
    public async Task Should_reuse_the_same_surface_answer_for_the_exact_domain_axis_and_tolerance()
    {
        var surface = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 20).ToBSplineSurface();
        await Assert.That(surface.ClosureMemoCount).IsEqualTo(0);
        await Assert.That(surface.IsClosed(SurfaceParameterAxis.U)).IsTrue();

        var answers = new bool[32];
        Parallel.For(0, answers.Length, i => answers[i] = surface.IsClosed(SurfaceParameterAxis.U));
        await Assert.That(answers.All(value => value)).IsTrue();
        await Assert.That(surface.ClosureMemoCount).IsEqualTo(1);

        var continuity = surface.EvaluateClosure(SurfaceParameterAxis.U);
        await Assert.That(continuity.IsClosed).IsTrue();
        await Assert.That(surface.EvaluateClosure(SurfaceParameterAxis.U)).IsEqualTo(continuity);
        await Assert.That(surface.ClosureMemoCount).IsEqualTo(2);

        var domain = surface.ActiveSurfaceBounds;
        var half = new Bounds2d(new ParameterInterval(domain.U.Min, domain.U.Midpoint), domain.V);
        await Assert.That(surface.IsClosed(SurfaceParameterAxis.U, half)).IsFalse();
        await Assert.That(surface.IsClosed(SurfaceParameterAxis.V)).IsFalse();
        var explicitTolerance = surface.IsClosed(SurfaceParameterAxis.U, domain, 0);
        await Assert.That(surface.IsClosed(SurfaceParameterAxis.U, domain, 0)).IsEqualTo(explicitTolerance);
        await Assert.That(surface.ClosureMemoCount).IsEqualTo(5);

        for (var i = 1; i <= 12; i++)
            await Assert.That(surface.IsClosed(SurfaceParameterAxis.U, domain, i * 1e-5)).IsTrue();
        await Assert.That(surface.ClosureMemoCount).IsEqualTo(8);
        await Assert.That(surface.IsClosed(SurfaceParameterAxis.U)).IsTrue();
        await Assert.That(surface.ClosureMemoCount).IsEqualTo(8);

        var translated = surface.Transform(Transform3d.Identity.Translate(new(100, -20, 5)));
        await Assert.That(translated.ClosureMemoCount).IsEqualTo(0);
        await Assert.That(translated.IsClosed(SurfaceParameterAxis.U)).IsTrue();
        await Assert.That(translated.ClosureMemoCount).IsEqualTo(1);
        await Assert.That(surface.ClosureMemoCount).IsEqualTo(8);
    }
}
