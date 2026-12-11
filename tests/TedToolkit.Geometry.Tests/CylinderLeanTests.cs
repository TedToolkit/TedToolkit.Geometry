// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/cone/p2.rs::lean_cylinder_keeps_the_parameters_and_changes_the_radius.

namespace TedToolkit.Geometry.Tests;

internal sealed class CylinderLeanTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_native_cylinder_chart_and_apply_the_radial_law(bool swap)
    {
        await Assert.That(Frame3d.TryCreate(new(1, 2, 3), new(1, 0, 0), new(0, 1, 0), out var frame)).IsTrue();
        var cylinder = new CylinderSurface3d(frame, 5);
        var original = SurfaceOfRevolution3d.CreateCylinder(frame, 5, new ParameterInterval(0, 10)).ToBSplineSurface();
        var source = swap ? original.SwapUV() : original;
        foreach (var slope in new[] { .1, -.1, 0 })
        {
            await Assert.That(source.TryLeanCylinder(cylinder, slope, 4, out var result, out var why)).IsTrue();
            await Assert.That(why).IsNull();
            var form = result!;
            await Assert.That(form.ActiveSurfaceBounds).IsEqualTo(source.ActiveSurfaceBounds);
            await Assert.That(form.KnotsU.SequenceEqual(source.KnotsU) && form.KnotsV.SequenceEqual(source.KnotsV)).IsTrue();
            await Assert.That(form.DegreeU == source.DegreeU && form.DegreeV == source.DegreeV).IsTrue();
            await Assert.That(form.Weights.SequenceEqual(source.Weights)).IsTrue();
            for (var i = 0; i <= 6; i++)
            for (var j = 0; j <= 3; j++)
            {
                var u = double.Lerp(source.DomainU.Start, source.DomainU.End, i / 6d);
                var v = double.Lerp(source.DomainV.Start, source.DomainV.End, j / 3d);
                var p = source.Evaluate(u, v);
                var q = form.Evaluate(u, v);
                var old = new Vector3d(p.X - 1, p.Y - 2, 0);
                var radial = new Vector3d(q.X - 1, q.Y - 2, 0);
                await Assert.That(Math.Abs(q.Z - p.Z)).IsLessThan(1e-9);
                await Assert.That(Math.Abs(radial.Length - (5 + slope * (p.Z - 3 - 4)))).IsLessThan(1e-9);
                await Assert.That(old.Cross(radial).Length).IsLessThan(25e-9);
                await Assert.That(old.Dot(radial)).IsGreaterThan(0d);
            }
        }
    }

    [Test]
    public async Task Should_preserve_the_source_and_diagnose_the_actual_refusal()
    {
        var cylinder = new CylinderSurface3d(default, 5);
        var form = SurfaceOfRevolution3d.CreateCylinder(default, 5, new ParameterInterval(0, 10)).ToBSplineSurface();
        var original = form.ControlPoints.ToArray();
        foreach (var (slope, height, reason) in new[]
        {
            (2d, 4d, CylinderLeanFailure.ConeClosesWithinSpan),
            (-.5, 0d, CylinderLeanFailure.ConeClosesWithinSpan),
            (double.NaN, 4d, CylinderLeanFailure.LeanNotFinite),
            (.1, double.NaN, CylinderLeanFailure.LeanNotFinite),
            (double.PositiveInfinity, 4d, CylinderLeanFailure.LeanNotFinite),
            (.1, double.NegativeInfinity, CylinderLeanFailure.LeanNotFinite),
            (1e308, -1e308, CylinderLeanFailure.LeanNotFinite),
        })
        {
            await Assert.That(form.TryLeanCylinder(cylinder, slope, height, out var result, out var failure)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(failure).IsEqualTo(reason);
        }
        await Assert.That(form.TryLeanCylinder(new(default, 6), double.NaN, 4, out var wrong, out var why)).IsFalse();
        await Assert.That(wrong).IsNull();
        await Assert.That(why).IsEqualTo(CylinderLeanFailure.NotACylinder);
        await Assert.That(form.TryLeanCylinder(cylinder, .1, 4, out var cone, out _)).IsTrue();
        await Assert.That(cone!.TryLeanCylinder(cylinder, .1, 4, out wrong, out why)).IsFalse();
        await Assert.That(wrong).IsNull();
        await Assert.That(why).IsEqualTo(CylinderLeanFailure.NotACylinder);
        await Assert.That(form.ControlPoints.SequenceEqual(original)).IsTrue();
    }
}
