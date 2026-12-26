// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCore solidcore-ops/tests/face_surface_eval.rs::a_point_on_a_cylinders_seam_is_its_own_nearest_from_the_middle.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class FaceNearestSaddleParityTests
{
    [Test]
    [Arguments(10d, 0d, 1e-9)]
    [Arguments(12d, 0d, 1e-9)]
    [Arguments(5d, 0d, 1e-9)]
    [Arguments(10d, 1e-10, 1.01e-7)]
    [Arguments(10d, -1e-10, 1.01e-7)]
    [Arguments(10d, 1e-8, 1.01e-7)]
    [Arguments(10d, -1e-8, 1.01e-7)]
    [Arguments(10d, Math.PI / 2, 1e-9)]
    public async Task Should_leave_the_opposite_generator_when_the_guess_is_at_the_cylinder_middle(
        double rho, double angle, double bound)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20);
        var face = BrepOperations.GetFaceSurface(BrepConverter.ToRecord(body), new(0));
        var (sin, cos) = Math.SinCos(angle);
        var target = new Point3d(rho * cos, rho * sin, 10);
        var expected = new Point3d(10 * cos, 10 * sin, 10);
        await Assert.That(face.Evaluate(face.Domain.Midpoint).X).IsEqualTo(-10d).Within(1e-12);
        await Assert.That(face.TryGetClosestPoint(target, out var closest)).IsTrue();
        await Assert.That(closest.Position.OffsetFrom(expected).Length).IsLessThanOrEqualTo(bound);
        await Assert.That(Math.Abs(closest.Distance - Math.Abs(rho - 10))).IsLessThanOrEqualTo(bound);
        await Assert.That(face.TryGetClosestPoint(target, face.Domain.Midpoint, out var explicitGuess)).IsTrue();
        await Assert.That(explicitGuess).IsEqualTo(closest);
    }

    [Test]
    public async Task Should_follow_the_negative_eigenvector_when_both_coordinate_sections_are_minima()
    {
        // z = 4(u - .5)(v - .5). At the center H = [1,-2;-2,1], so either
        // coordinate line is uphill, while the diagonal reaches the two minima.
        var form = new BSplineSurface(1, 1,
            [new(0, 0, 1), new(0, 1, -1), new(1, 0, -1), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(form);
        var support = sheet.GetFaceSurface(new(0));
        var target = new Point3d(.5, .5, .5);
        await Assert.That(support.TryGetClosestPoint(target, out var foot)).IsTrue();
        await Assert.That(foot.Distance).IsEqualTo(Math.Sqrt(3d / 16)).Within(1e-12);
        await Assert.That(Math.Abs(foot.Parameters.X - .5)).IsEqualTo(.25).Within(1e-10);
        await Assert.That(foot.Parameters.Y).IsEqualTo(foot.Parameters.X).Within(1e-10);
        await Assert.That(foot.Position.Z).IsEqualTo(.25).Within(1e-10);
    }

    [Test]
    [Arguments(10d)]
    [Arguments(1e3)]
    [Arguments(1e5)]
    [Arguments(1e7)]
    public async Task Should_keep_a_whole_circle_of_equal_distance_at_large_scale(double radius)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, radius, 20);
        var chart = body.GetFaceSurface(new(0));
        await Assert.That(chart.TryGetClosestPoint(new(0, 0, 10), out var foot)).IsTrue();
        await Assert.That(foot.Distance).IsEqualTo(radius).Within(Math.Min(1e-9, 2e-15 * radius));
        await Assert.That(foot.Parameters.X).IsEqualTo(chart.Domain.Midpoint.X).Within(1e-7);
    }
}
