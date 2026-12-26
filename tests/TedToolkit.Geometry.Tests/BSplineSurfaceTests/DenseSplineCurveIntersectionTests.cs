// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Dense local span search regression for the native full-size fuselage offset witness.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class DenseSplineCurveIntersectionTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_intersect_a_dense_sheet_without_charging_disjoint_knot_cells(bool rational)
    {
        // 450 x 450 nonzero knot cells exceed the recursive contact budget, although
        // a vertical line only meets one (or the incident cells at a knot line).
        const int count = 451;
        var knots = new double[count + 2];
        for (var i = 0; i < count; i++)
            knots[i + 1] = i;
        knots[^1] = count - 1;
        var controls = new Point3d[count * count];
        var weights = rational ? new double[controls.Length] : [];
        for (var u = 0; u < count; u++)
        for (var v = 0; v < count; v++)
        {
            var index = u * count + v;
            controls[index] = new(u, v, .0001 * (u * u + v * v));
            if (rational)
                weights[index] = (1 + .125 * (u % 3)) * (1 + .125 * (v % 3));
        }
        var surface = new BSplineSurface(1, 1, controls, knots, knots, weights);
        foreach (var uv in new Point2d[] { new(225.25, 170.75), new(225, 171) })
        {
            var expected = surface.Evaluate(uv.X, uv.Y);
            var ray = new Line3d(expected.Along(new Vector3d(0, 0, 1), 100), new(0, 0, -1));
            var hits = surface.IntersectCurve(ray, 1e-7, new(0, 200));
            await Assert.That(hits.Overlaps.IsEmpty).IsTrue();
            await Assert.That(hits.Points.Length).IsEqualTo(1);
            var hit = hits.Points[0];
            await Assert.That(hit.CurveParameter).IsEqualTo(100).Within(1e-6);
            await Assert.That(hit.SurfacePoint.OffsetFrom(expected).Length).IsLessThan(1e-6);
            await Assert.That(hit.SurfaceParameters.OffsetFrom(uv).Length).IsLessThan(1e-5);
        }
    }
}
