// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native solidcore-ops/src/contact.rs::issue_33609_flush_contact_requires_face_overlap.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class FlushContactOverlapParityTests
{
    [Test]
    [Arguments(20d, 0d)]
    [Arguments(100d, 0d)]
    [Arguments(10d, 0d)]
    [Arguments(10d, 10d)]
    public async Task Should_reject_coplanar_separated_and_boundary_only_faces(double x, double y)
    {
        var target = Box(default, 10, 10, 10);
        var tool = Box(new(x, y, 10), 10, 10, 10);
        await Assert.That(target.FindFlushContactPoints(tool).Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_reject_a_tool_inside_a_through_hole_and_disjoint_rotated_squares()
    {
        var ring = Brep.Boolean(Box(default, 10, 10, 10), Box(new(2, 2, -1), 6, 6, 12), BrepBooleanOperation.Difference);
        var inHole = Box(new(3, 3, 10), 4, 4, 10);
        await Assert.That(ring.FindFlushContactPoints(inHole).Length).IsEqualTo(0);

        var rotation = Transform3d.CreateAxisRotation(default, new(0, 0, 1), Math.PI / 4);
        var first = Box(new(-2, -2, 0), 4, 4, 10).Transform(rotation);
        var second = Box(new(2.2, -2, 10), 4, 4, 10).Transform(rotation);
        await Assert.That(first.GetBounds(BrepBoundsMode.Tight).MinimumDistanceTo(second.GetBounds(BrepBoundsMode.Tight)))
            .IsEqualTo(0);
        await Assert.That(first.FindFlushContactPoints(second).Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_find_partial_and_crossing_faces_even_without_interior_centroids_or_vertices()
    {
        var target = Box(default, 10, 10, 10);
        var partial = Box(new(8, 0, 10), 10, 10, 10);
        await AssertCentroid(target.FindFlushContactPoints(partial), new(13, 5, 10));

        var barX = Box(new(0, 1, 0), 10, 2, 10);
        var barY = Box(new(1, 0, 10), 2, 10, 10);
        await AssertCentroid(BrepOperations.FindFlushContactPoints(BrepConverter.ToRecord(barX),
            BrepConverter.ToRecord(barY)), new(2, 5, 10));
    }

    [Test]
    public async Task Should_distinguish_curved_boundary_overlap_from_single_point_tangency()
    {
        var box = Box(default, 10, 10, 10);
        var overlap = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(11, 5, 10)), 2, 5);
        var tangent = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(12, 5, 10)), 2, 5);
        await AssertCentroid(box.FindFlushContactPoints(overlap), new(11, 5, 10));
        await Assert.That(box.FindFlushContactPoints(tangent).Length).IsEqualTo(0);
    }

    private static Brep Box(Point3d origin, double width, double depth, double height) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin.OffsetFrom(default)), width, depth, height);

    private static async Task AssertCentroid(Point3d[] points, Point3d expected)
    {
        await Assert.That(points.Length).IsEqualTo(1);
        await Assert.That(points[0].OffsetFrom(expected).Length).IsLessThan(1e-6);
    }
}
