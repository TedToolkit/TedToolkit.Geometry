// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlaneIntersectionParityTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    // SolidCore geom/plane_height.rs::tests::a_line_meets_the_planes_it_crosses_and_not_one_it_runs_along.
    [Test]
    public async Task Should_find_only_crossing_planes_and_keep_the_infinite_line()
    {
        var from = new Point3d(0, 1, 2);
        var to = new Point3d(1, 1, 2);
        (Vector3d Normal, double Height)[] planes = [(X, 5), (Y, 1), (Z, 0)];
        var hit = Plane3d.IntersectLineWithPlanes(from, to, planes, 1e-9).Single();
        await Assert.That(hit.Point).IsEqualTo(new Point3d(5, 1, 2));
        await Assert.That(hit.Distance).IsEqualTo(5d);
        await Assert.That(Plane3d.IntersectLineWithPlanes(from, from, planes, 1e-9).Length).IsEqualTo(0);

        var portable = BrepOperations.IntersectLineWithPlanes(new(0, 1, 2), new(1, 1, 2),
            [(new(1, 0, 0), 5), (new(0, 1, 0), 1), (new(0, 0, 1), 0)], 1e-9).Single();
        await Assert.That(portable.Point).IsEqualTo(new Coordinate3(5, 1, 2));
        await Assert.That(portable.Distance).IsEqualTo(5d);
    }

    [Test]
    public async Task Should_keep_plane_order_and_skip_candidates_at_the_parallel_threshold()
    {
        var nearParallel = new Vector3d(1e-9, 1, 0);
        var to = new Point3d(1, 0, 0);
        var hits = Plane3d.IntersectLineWithPlanes(default, to, [(X, 5), (nearParallel, 3), (X, -2), (X, 0), (X, 5)], .5);
        var portable = BrepOperations.IntersectLineWithPlanes(default, new(1, 0, 0),
            [(new(1, 0, 0), 5), (new(1e-9, 1, 0), 3), (new(1, 0, 0), -2), (new(1, 0, 0), 0), (new(1, 0, 0), 5)], .5);
        double[] expectedPoints = [5, -2, 0, 5];
        double[] expectedDistances = [5, 2, 0, 5];
        await Assert.That(hits.Select(hit => hit.Point.X).SequenceEqual(expectedPoints)).IsTrue();
        await Assert.That(hits.Select(hit => hit.Distance).SequenceEqual(expectedDistances)).IsTrue();
        await Assert.That(portable.Select(hit => hit.Point.X).SequenceEqual(expectedPoints)).IsTrue();
        await Assert.That(portable.Select(hit => hit.Distance).SequenceEqual(expectedDistances)).IsTrue();
        await Assert.That(Plane3d.IntersectLineWithPlanes(default, to, [(X, 5)], 1).Length).IsEqualTo(0);
        await Assert.That(Plane3d.IntersectLineWithPlanes(default, to, [(X, double.NaN)], 0).Length).IsEqualTo(0);
    }

    // SolidCore geom/plane_height.rs::tests::three_planes_meet_at_a_box_corner_and_not_along_a_ridge.
    [Test]
    public async Task Should_find_a_unique_corner_and_reject_planes_sharing_a_ridge()
    {
        var s = Math.Sqrt(.5);
        await Assert.That(Plane3d.IntersectThreePlanes((X, 2), (Y, 3), (Z, 4))).IsEqualTo(new Point3d(2, 3, 4));
        await Assert.That(Plane3d.IntersectThreePlanes((X, 0), (Y, 0), (new(s, s, 0), 0))).IsNull();
        await Assert.That(BrepOperations.IntersectThreePlanes((new(1, 0, 0), 2), (new(0, 1, 0), 3), (new(0, 0, 1), 4)))
            .IsEqualTo(new Coordinate3(2, 3, 4));
        await Assert.That(BrepOperations.IntersectThreePlanes((new(1, 0, 0), 0), (new(0, 1, 0), 0), (new(s, s, 0), 0))).IsNull();
    }

    [Test]
    public async Task Should_apply_the_native_triple_product_threshold_before_solving()
    {
        await Assert.That(Plane3d.IntersectThreePlanes((X, 0), (Y, 0), (new(1, 0, Math.BitDecrement(1e-9)), 0))).IsNull();
        await Assert.That(Plane3d.IntersectThreePlanes((X, 0), (Y, 0), (new(1, 0, 1e-9), 0))).IsEqualTo(new Point3d(0, 0, 0));
        await Assert.That(Plane3d.IntersectThreePlanes((X, 0), (Y, 0), (new(0, 0, 2), 0))).IsNull();
        await Assert.That(Plane3d.IntersectThreePlanes((X, 2), (Y, double.PositiveInfinity), (Z, 4))).IsNull();
    }
}
