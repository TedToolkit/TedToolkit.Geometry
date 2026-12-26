// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic_far_from and coincident cover witnesses in surface/surface/p3.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class TangentPlaneRoundParityTests
{
    private const double Tolerance = 1e-6;
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));

    [Test]
    public async Task Should_reject_the_tube_rising_from_the_plane_and_leave_the_covering_chart_intact()
    {
        // The first rim touches z = 0. The middle of the same quarter lies at z = 3/sqrt(2).
        var plane = Plane.CreatePatch(new(-1, -1, 1, 1));
        var before = plane.ActiveSurfaceBounds;
        var torus = new TorusFaceLabel(Frame3d.Identity, 10, 3, 0);
        var quarter = SurfaceSplineForm.Create(torus, new(0, 0, Math.PI / 2, Math.PI / 2)).Spline;
        var middle = quarter.ActiveSurfaceBounds.Midpoint;
        await Assert.That(Math.Abs(quarter.Evaluate(middle.X, 0).Z)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(quarter.Evaluate(middle.X, middle.Y).Z - 3 / Math.Sqrt(2))).IsLessThan(1e-12);
        var refusal = plane.CoverCoincidentSurface(quarter, Tolerance);
        await Assert.That(refusal.Status).IsEqualTo(CoincidentSurfaceCoverStatus.NotProved);
        await Assert.That(refusal.Fold.HasValue).IsFalse();
        await Assert.That(plane.ActiveSurfaceBounds).IsEqualTo(before);

        var whole = SurfaceSplineForm.Create(torus, new(0, 0, Math.Tau, Math.Tau)).Spline;
        await Assert.That(whole.CoverCoincidentSurface(quarter, Tolerance).Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
    }

    [Test]
    public async Task Should_defer_an_on_support_middle_and_preserve_a_tangent_contact()
    {
        // A plane tangent at x=2 to a cylinder about Z still fails the complete cover.
        var wall = new PlanarSurface3d(new(2, 0, 0), new(0, 1, 0), new(0, 0, 1)).CreatePatch(new(-2, 0, 2, 1));
        var tube = SurfaceSplineForm.Create(new CylinderFaceLabel(default, 2), new(0, 0, Math.Tau, 1)).Spline;
        var middle = tube.ActiveSurfaceBounds.Midpoint;
        await Assert.That(wall.CoverCoincidentSurface(tube, Tolerance).Status).IsEqualTo(CoincidentSurfaceCoverStatus.NotProved);
        await Assert.That(tube.CoverCoincidentSurface(wall, Tolerance).Status).IsEqualTo(CoincidentSurfaceCoverStatus.NotProved);
        await Assert.That(tube.CoverCoincidentSurface(tube, Tolerance, new Bounds2d(0, 0, middle.X, 1)).Status)
            .IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        await Assert.That(() => wall.CoverCoincidentSurface(tube, Tolerance, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_only_reject_finite_points_far_past_both_cover_thresholds()
    {
        var ring = new TorusSurface3d(default, 10, 3);
        await Assert.That(BSplineSurface.AnalyticCoverRejects(Plane, new(0, 0, 1), Tolerance)).IsTrue();
        await Assert.That(BSplineSurface.AnalyticCoverRejects(Plane, new(5, 7, 1e-9), Tolerance)).IsFalse();
        await Assert.That(BSplineSurface.AnalyticCoverRejects(ring, new(13.5, 0, 0), Tolerance)).IsTrue();
        await Assert.That(BSplineSurface.AnalyticCoverRejects(ring, new(13, 0, 0), Tolerance)).IsFalse();
        await Assert.That(BSplineSurface.AnalyticCoverRejects(ring, new(13.5, 0, 0), 1e-3)).IsFalse();
        await Assert.That(BSplineSurface.AnalyticCoverRejects(new ConeSurface3d(default, 1, .5), new(0, 0, 100), Tolerance))
            .IsFalse();
        await Assert.That(BSplineSurface.AnalyticCoverRejects(Plane, new(0, 0, double.PositiveInfinity), Tolerance)).IsFalse();
        await Assert.That(BSplineSurface.AnalyticCoverRejects(Plane, new(0, 0, 1), double.MaxValue)).IsFalse();
        foreach (var gap in new[] { 0d, Tolerance })
        {
            var limit = Math.Max(1000 * gap, 10 * Brep.DefaultTolerance);
            await Assert.That(BSplineSurface.AnalyticCoverRejects(Plane, new(0, 0, -limit), gap)).IsFalse();
            await Assert.That(BSplineSurface.AnalyticCoverRejects(Plane, new(0, 0, Math.BitIncrement(limit)), gap)).IsTrue();
        }
    }

    [Test]
    public async Task Should_measure_the_unbounded_cylinder_and_sphere_on_both_sides()
    {
        var cylinder = new CylinderSurface3d(default, 2);
        var sphere = new SphereSurface3d(default, 2);
        var axial = new Point3d(2, 0, 10);
        await Assert.That(BSplineSurface.AnalyticCoverRejects(cylinder, axial, Tolerance)).IsFalse();
        await Assert.That(BSplineSurface.AnalyticCoverRejects(sphere, axial, Tolerance)).IsTrue();
        foreach (var support in new ISurface3d[] { cylinder, sphere })
        {
            await Assert.That(BSplineSurface.AnalyticCoverRejects(support, new(2, 0, 0), Tolerance)).IsFalse();
            await Assert.That(BSplineSurface.AnalyticCoverRejects(support, new(3, 0, 0), Tolerance)).IsTrue();
            await Assert.That(BSplineSurface.AnalyticCoverRejects(support, default, Tolerance)).IsTrue();
        }
    }
}
