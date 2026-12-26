// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepRayBoundsParityTests
{
    // query/face/p1.rs::the_ray_box_holds_a_linear_face_that_bulges_between_interior_knots.
    [Test]
    public async Task Should_hold_a_linear_face_that_bulges_between_interior_knots(CancellationToken cancellationToken)
    {
        var controls = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            controls[3 * i + j] = new(i / 2d, j / 2d, i == 1 && j == 1 ? 2 : 0);
        var surface = new BSplineSurface(2, 1, controls, [0, 0, 0, 1, 1, 1], [0, 0, .5, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface);
        var bulge = surface.Evaluate(.5, .5);
        await Assert.That(bulge).IsEqualTo(new Point3d(.5, .5, 1));
        var loose = sheet.GetBounds(BrepBoundsMode.Loose);
        await Assert.That(loose.Max.Z).IsLessThan(.5);
        var rayBounds = sheet.GetRayBounds(cancellationToken);
        await Assert.That(rayBounds.Max.Z).IsGreaterThanOrEqualTo(1d);
        await Assert.That(rayBounds.Contains(bulge)).IsTrue();
        var portable = BrepOperations.GetRayBounds(BrepConverter.ToRecord(sheet), cancellationToken);
        await Assert.That(portable.Contains(bulge)).IsTrue();
        await Assert.That(portable.Max.Z).IsEqualTo(rayBounds.Max.Z).Within(1e-8);

        // The horizontal ray passes above all boundary edges but through the face itself.
        var hits = sheet.RayIntersection(new(-1, .5, .5), new(1, 0, 0));
        await Assert.That(hits.Length).IsGreaterThan(0);
        await Assert.That(hits[0].Point.Z).IsEqualTo(.5).Within(1e-6);
        await Assert.That(rayBounds.Contains(hits[0].Point, 1e-6)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_shape_extent_and_report_an_empty_or_cancelled_query()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(3, 4, 5)), 7, 8, 9);
        var bounds = box.GetRayBounds();
        await Assert.That(bounds.Contains(new(3, 4, 5))).IsTrue();
        await Assert.That(bounds.Contains(new(10, 12, 14))).IsTrue();
        await Assert.That(() => box.GetRayBounds(new(true))).Throws<OperationCanceledException>();
        var empty = new Brep([], [], [], [], [], []);
        await Assert.That(empty.GetRayBounds().IsInitial).IsTrue();
    }

    [Test]
    public async Task Should_include_authored_entity_tolerances_above_the_body_default()
    {
        BrepVertex[] vertices = [new(new Point3d(2, 3, 4)) { Tolerance = .25 }];
        BrepEdge[] edges = [new(new LineSegment3d(new(5, 6, 7), new(6, 6, 7)), new(0, 1), null, null) { Tolerance = .5 }];
        var shape = new Brep(vertices, edges, [], [], [], []);
        var bounds = shape.GetRayBounds();
        await Assert.That(bounds.Contains(new(1.75, 2.75, 3.75))).IsTrue();
        await Assert.That(bounds.Contains(new(6.5, 6.5, 7.5))).IsTrue();

        Point3d[] controls = [new(0, 0, 0), new(0, .5, 0), new(0, 1, 0),
            new(.5, 0, 0), new(.5, .5, 2), new(.5, 1, 0),
            new(1, 0, 0), new(1, .5, 0), new(1, 1, 0)];
        var support = new BSplineSurface(2, 2, controls, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(support);
        var record = BrepConverter.ToRecord(sheet);
        var padded = BrepConverter.ToKernel(record with { Faces = [record.Faces[0] with { Tolerance = .25 }] });
        await Assert.That(padded.GetRayBounds().Contains(new(1.25, 1.25, 2.25))).IsTrue();
    }
}
