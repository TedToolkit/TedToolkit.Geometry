// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the quintic circle and plane block of my_test_curve_properties in USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class CurvePropertiesTests
{
    [Test]
    public async Task Should_preserve_the_original_curve_property_checks()
    {
        var circle = new Circle3d(Frame3d.Identity, 1);
        var curve = new CircularArc3d(circle, 0, Math.Tau).ToBSplineCurve(CircularSplineDegree.Quintic);
        var plane = new Plane3d(new(0, .99999, 0), new(0, 1, 0));
        var hits = curve.IntersectPlane(plane, coplanarTolerance: 1e-5);
        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].Point.X > 0 && hits[1].Point.X < 0).IsTrue();
        foreach (var hit in hits)
        {
            await Assert.That(hit.IsRange).IsFalse();
            await Assert.That(Math.Abs(hit.Point.Y - .99999)).IsLessThanOrEqualTo(1e-12);
        }
    }
}
