// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/normal_cone.rs::a_plane_square_to_a_cylinder_has_the_tolerance_as_its_reach_with_no_pieces.

namespace TedToolkit.Geometry.Tests;

internal sealed class NormalConeCrossingParityTests
{
    private const double Tolerance = 1e-5;
    private static readonly CylinderSurface3d Cylinder = new(default, 2);
    private static readonly ParameterInterval Full = new(0, Math.Tau);

    [Test]
    public async Task Should_bound_the_square_drilled_rim_by_the_tolerance_in_either_order()
    {
        var centre = new Point3d(0, 0, 1);
        var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 0, 1)), 2);
        var plane = new PlanarSurface3d(centre, new(1, 0, 0), new(0, 1, 0));
        var reach = SurfaceNormalCones.GetIntersectionCrossingReach(circle, Full, plane, Cylinder, Tolerance);
        await Assert.That(reach.HasValue).IsTrue();
        await Assert.That(reach.GetValueOrDefault()).IsGreaterThanOrEqualTo(Tolerance);
        await Assert.That(reach.GetValueOrDefault()).IsLessThanOrEqualTo(Tolerance * (1 + 1e-12));
        var reversed = SurfaceNormalCones.GetIntersectionCrossingReach(circle, Full, Cylinder, plane, Tolerance);
        await Assert.That(reversed).IsEqualTo(reach);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(.019999)]
    public async Task Should_prove_the_whole_support_bound_without_opening_the_trace(double lean)
    {
        var trace = new TraceWithoutHull();
        var forward = Tilted(lean);
        var backward = new PlanarSurface3d(default, forward.AxisV, forward.AxisU);
        var exact = Tolerance / Math.Cos(lean);
        foreach (var plane in new[] { forward, backward })
        {
            var reach = SurfaceNormalCones.GetIntersectionCrossingReach(trace, Full, Cylinder, plane, Tolerance);
            await Assert.That(reach.HasValue).IsTrue();
            await Assert.That(reach.GetValueOrDefault()).IsGreaterThanOrEqualTo(exact);
            await Assert.That(reach.GetValueOrDefault()).IsLessThanOrEqualTo(exact * (1 + 1e-12));
        }
    }

    [Test]
    public async Task Should_fall_back_to_the_trace_for_a_thirty_degree_ellipse()
    {
        var lean = Math.PI / 6;
        var plane = Tilted(lean);
        await Assert.That(Frame3d.TryCreate(default, plane.AxisU, plane.AxisV, out var frame)).IsTrue();
        var ellipse = new Ellipse3d(frame, 2, 2 / Math.Cos(lean));
        var reach = SurfaceNormalCones.GetIntersectionCrossingReach(ellipse, Full, plane, Cylinder, Tolerance);
        var exact = Tolerance / Math.Sin(Math.PI / 2 - lean);
        await Assert.That(reach.HasValue).IsTrue();
        await Assert.That(reach.GetValueOrDefault()).IsGreaterThanOrEqualTo(exact);
        await Assert.That(reach.GetValueOrDefault()).IsLessThanOrEqualTo(1.05 * exact);
    }

    [Test]
    public async Task Should_keep_the_rounding_guard_the_support_kind_and_the_public_input_checks()
    {
        var trace = new TraceWithoutHull();
        var plane = Tilted(0);
        // Even an exact .02 radian lean exceeds the admitted window after outward rounding.
        await Assert.That(SurfaceNormalCones.GetIntersectionCrossingReach(trace, Full, Tilted(.02), Cylinder, Tolerance)).IsNull();
        await Assert.That(SurfaceNormalCones.GetIntersectionCrossingReach(trace, Full, plane,
            new ConeSurface3d(default, 2, 1e-12), Tolerance)).IsNull();
        await Assert.That(SurfaceNormalCones.GetIntersectionCrossingReach(trace, Full, plane, Cylinder, 0)).IsNull();
        await Assert.That(SurfaceNormalCones.GetIntersectionCrossingReach(trace, new(0, 0), plane, Cylinder, Tolerance)).IsNull();
        await Assert.That(SurfaceNormalCones.GetIntersectionCrossingReach(trace, new(-1, 0), plane, Cylinder, Tolerance)).IsNull();
        await Assert.That(() => SurfaceNormalCones.GetIntersectionCrossingReach(trace, Full, plane, Cylinder, Tolerance,
            new CancellationToken(true))).Throws<OperationCanceledException>();
    }

    private static PlanarSurface3d Tilted(double lean) => new(default, new(1, 0, 0), new(0, Math.Cos(lean), Math.Sin(lean)));

    private sealed class TraceWithoutHull : ICurve3d
    {
        public double DomainStart => 0;
        public double DomainEnd => Math.Tau;
        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) =>
            throw new InvalidOperationException("A global angle bound needs no sample from the curve.");
    }
}
