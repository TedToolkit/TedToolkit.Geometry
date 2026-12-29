// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::an_edge_tolerance_covers_a_pcurve_gap_between_its_samples.

using TedToolkit.Geometry.Convert.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepRotatedPcurveGapParityTests
{
    private const double Stated = 1e-5;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_cover_the_five_generated_trims_between_uniform_stations(bool rotated)
    {
        var (patch, vertices) = Patch(rotated);
        var most = 2 * (.00075 * Math.Sqrt(1.01) * 1.001 + .01 * Stated);
        for (var i = 0; i < vertices.Length; i++)
        {
            var (edge, guide) = Side(vertices, i, rotated);
            var sampled = 0d;
            var worst = 0d;
            for (var k = 0; k <= 1024; k++)
            {
                var t = k / 1024d;
                var uv = guide.Evaluate(t);
                // S(u,v) = (10u,10v,uv). The right edge has u > 1 between
                // stations, so evaluate its polynomial continuation without clamping.
                var lifted = Turn(new(10 * uv.X, 10 * uv.Y, uv.X * uv.Y), rotated);
                var gap = lifted.OffsetFrom(edge.Curve.Evaluate(t)).Length;
                worst = Math.Max(worst, gap);
                if (k % 64 == 0)
                    sampled = Math.Max(sampled, gap);
            }

            await Assert.That(sampled).IsLessThan(1e-12);
            await Assert.That(worst).IsGreaterThanOrEqualTo(.00075 * (1 - 1e-9));
            var certified = StepGeometryReader.TryProveSplineEdgeTolerance(edge, guide, patch, Stated, Stated, out var reach, out var fit);
            await Assert.That(certified).IsTrue();
            await Assert.That(fit).IsEqualTo(reach);
            await Assert.That(.5 * reach).IsGreaterThanOrEqualTo(worst);
            await Assert.That(reach).IsLessThanOrEqualTo(most);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_hold_a_wider_edge_allowance_and_return_an_over_budget_gap_to_sampling(bool rotated)
    {
        var (patch, vertices) = Patch(rotated);
        var (edge, guide) = Side(vertices, 0, rotated);
        var held = StepGeometryReader.TryProveSplineEdgeTolerance(edge, guide, patch, Stated, .002, out var reach, out var covered);
        await Assert.That(held).IsTrue();
        await Assert.That(reach).IsEqualTo(0d);
        await Assert.That(covered).IsGreaterThan(.001);
        await Assert.That(covered).IsLessThan(.002);

        // assembly.rs::raise_edges limits the increase to 1000 times the body allowance.
        // At 1e-6 the limit is .001 mm, below twice the .00075 mm peak.
        var allowed = StepGeometryReader.TryProveSplineEdgeTolerance(edge, guide, patch, 1e-6, 1e-6, out _, out _);
        await Assert.That(allowed).IsFalse();
    }

    private static (BSplineSurface Patch, Point3d[] Vertices) Patch(bool rotated)
    {
        // The first side is split at x=5 so the whole-boundary shortcut cannot apply.
        Point3d[] vertices = [default, new(5, 0, 0), new(10, 0, 0), new(10, 10, 1), new(0, 10, 0)];
        var surface = new BSplineSurface(1, 1,
            [Turn(vertices[0], rotated), Turn(vertices[4], rotated), Turn(vertices[2], rotated), Turn(vertices[3], rotated)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        return (surface, vertices);
    }

    private static (SurfaceBoundaryEdge Edge, BSplineCurve2d Guide) Side(Point3d[] vertices, int index, bool rotated)
    {
        var a = vertices[index];
        var b = vertices[(index + 1) % vertices.Length];
        var quarter = a.Along(b.OffsetFrom(a), .25);
        var spatial = new BSplineCurve(2, [Turn(a, rotated), Turn(quarter, rotated), Turn(b, rotated)], [0, 0, 0, 1, 1, 1]);
        // topology_tests.rs::trims_patch maps back before inserting knots. The kernel
        // supplies this trim after the STEP reader has checked producer-authored trims.
        var local = Array.ConvertAll(spatial.ControlPoints.ToArray(), point => Turn(point, rotated, inverse: true));
        var refined = new BSplineCurve(2, local, spatial.Knots).InsertKnots([1d / 64, 2d / 64, 3d / 64]);
        var poles = Array.ConvertAll(refined.ControlPoints.ToArray(), p => new Point2d(p.X / 10, p.Y / 10));
        poles[2] = new(poles[2].X + 1e-4, poles[2].Y);
        return (new(spatial, new(0, 1)), new(2, poles, refined.Knots));
    }

    // Unit quaternion (1,2,3,4)/sqrt(30), in the pin's row order. Its inverse is its transpose.
    private static Point3d Turn(Point3d p, bool rotated, bool inverse = false)
    {
        if (!rotated)
            return p;
        return inverse
            ? new(-20d / 30 * p.X + 20d / 30 * p.Y + 10d / 30 * p.Z,
                4d / 30 * p.X - 10d / 30 * p.Y + 28d / 30 * p.Z,
                22d / 30 * p.X + 20d / 30 * p.Y + 4d / 30 * p.Z)
            : new(-20d / 30 * p.X + 4d / 30 * p.Y + 22d / 30 * p.Z,
                20d / 30 * p.X - 10d / 30 * p.Y + 20d / 30 * p.Z,
                10d / 30 * p.X + 28d / 30 * p.Y + 4d / 30 * p.Z);
    }
}
