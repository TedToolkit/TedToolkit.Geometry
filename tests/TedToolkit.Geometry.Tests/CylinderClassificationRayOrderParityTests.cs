// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCore query/brep.rs::body_cylinders, classify_rays and point_3d_classify.

namespace TedToolkit.Geometry.Tests;

internal sealed class CylinderClassificationRayOrderParityTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    public async Task Should_classify_tangent_lines_on_both_sides_of_the_cylinder_and_keep_boundary_precedence()
    {
        var frame = Frame3d.Identity.Translate(new(0, 50, 0));
        var body = BrepPrimitives.CreateCylinder(frame, 30, 20);
        var preparation = body.PrepareRayQueries();
        foreach (var point in new Point3d[] { new(-40, 20, 10), new(40, 80, 10) })
        {
            await CheckOrder(body, preparation, point, 0, Y, Z, X);
            await Assert.That(body.ClassifyPoint(point).Region).IsEqualTo(new BrepRegionId(0));
        }
        var middle = new Point3d(0, 50, 10);
        await CheckOrder(body, preparation, middle, 0, X, Y, Z);
        await Assert.That(body.ClassifyPoint(middle, includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        var wall = new Point3d(0, 20, 10);
        await CheckOrder(body, preparation, wall, 0, Y, X, Z);
        await Assert.That(body.ClassifyPoint(wall).Location).IsEqualTo(BrepPointLocation.Face);
    }

    [Test]
    public async Task Should_move_the_whole_pair_at_the_inclusive_band_and_preserve_order_on_both_sides()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20);
        var preparation = body.PrepareRayQueries();
        const double tolerance = 1d / 1024;
        const double band = 10 * tolerance;
        await CheckOrder(body, preparation, new(-8, 5 + band, 10), tolerance, Y, Z, X);
        await CheckOrder(body, preparation, new(-8, Math.BitIncrement(5 + band), 10), tolerance, X, Y, Z);
        await CheckOrder(body, preparation, new(-8, 5 - band, 10), tolerance, Y, Z, X);
        await CheckOrder(body, preparation, new(-8, Math.BitDecrement(5 - band), 10), tolerance, X, Y, Z);
        await CheckOrder(body, preparation, new(5, -8, 10), tolerance, X, Z, Y);
        await CheckOrder(body, preparation, new(5, 5, 10), tolerance, Z, X, Y);
        await CheckOrder(body, preparation, new(5, 5, 10), 1, X, Y, Z);
    }

    [Test]
    public async Task Should_use_the_infinite_line_against_the_rotated_axis_and_leave_a_box_in_source_order()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.FromPlane(new(1, 0, 0), 0), 5, 20);
        var preparation = body.PrepareRayQueries();
        var point = new Point3d(40, 0, 5);
        // X follows the wall and Y is tangent, even beyond the top of the modeled wall.
        await CheckOrder(body, preparation, point, 1e-7, Z, X, Y);
        await Assert.That(body.ClassifyPoint(point, includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        await CheckOrder(box, box.PrepareRayQueries(), new(5, 5, 5), 1e-5, X, Y, Z);
        await Assert.That(box.ClassifyPoint(new(5, 5, 5)).Region).IsEqualTo(new BrepRegionId(1));
    }

    private static async Task CheckOrder(Brep body, PreparedBrepRayQueries preparation, Point3d point, double tolerance,
        Vector3d first, Vector3d second, Vector3d third)
    {
        var rays = body.ReadClassificationRays(point, tolerance, preparation).ToArray();
        Vector3d[] expected = [first, first.Scale(-1), second, second.Scale(-1), third, third.Scale(-1)];
        await Assert.That(rays.SequenceEqual(expected)).IsTrue();
    }
}
