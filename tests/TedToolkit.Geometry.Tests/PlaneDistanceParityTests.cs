// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlaneDistanceParityTests
{
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Plane3d Xy = new(default, Z);

    [Test]
    public async Task Should_measure_perpendicular_height_and_keep_the_first_nearest_point()
    {
        // cad-geom/plane_geom.rs::a_plane_runs_on_for_ever_so_its_gap_is_the_height_of_the_nearest_point.
        Point3d[] above = [new(30, 40, 5), new(40, 50, 15)];
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, AsPoints(above), out var nearest)).IsTrue();
        await Assert.That(nearest).IsEqualTo(new PlaneDistanceWitness(5, new(30, 40, 0), above[0]));

        // Changing the drawing origin within the same plane leaves the witnesses unchanged.
        var translatedPlane = new Plane3d(new(-500, 200, 0), Z);
        await Assert.That(PlaneDistanceQueries.TryGetGap(translatedPlane, AsPoints(above), out nearest)).IsTrue();
        await Assert.That(nearest).IsEqualTo(new PlaneDistanceWitness(5, new(30, 40, 0), above[0]));

        Point3d[] below = [new(1, 2, -7), new(1, 2, -3)];
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, AsPoints(below), out nearest)).IsTrue();
        await Assert.That(nearest).IsEqualTo(new PlaneDistanceWitness(3, new(1, 2, 0), below[1]));

        var mirrored = new Plane3d(new(0, 0, 2), new(0, 0, -1));
        await Assert.That(PlaneDistanceQueries.TryGetGap(mirrored, AsPoints([new(9, 9, 5)]), out nearest)).IsTrue();
        await Assert.That(nearest).IsEqualTo(new PlaneDistanceWitness(3, new(9, 9, 2), new(9, 9, 5)));

        Point3d[] tied = [new(7, 0, 5), new(8, 0, -5)];
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, AsPoints(tied), out nearest)).IsTrue();
        await Assert.That(nearest.PointOnShape).IsEqualTo(tied[0]);
    }

    [Test]
    public async Task Should_keep_real_triangle_crossings_distinct_from_separate_pieces()
    {
        // cad-geom/plane_geom.rs::a_triangle_across_the_plane_has_no_gap.
        Triangle3d crossing = new(new(30, 40, -5), new(30, 40, 5), new(36, 40, 5));
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, [crossing], out var gap)).IsTrue();
        await Assert.That(gap).IsEqualTo(new PlaneDistanceWitness(0, new(30, 40, 0), new(30, 40, 0)));

        var touching = AsPoints([new(1, 1, 0), new(1, 1, 4)]);
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, touching, out gap)).IsTrue();
        await Assert.That(gap).IsEqualTo(new PlaneDistanceWitness(0, new(1, 1, 0), new(1, 1, 0)));

        // cad-geom/plane_geom.rs::pieces_on_both_sides_are_not_a_crossing.
        var separated = AsPoints([new(1, 1, -3), new(1, 1, 2)]);
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, separated, out gap)).IsTrue();
        await Assert.That(gap).IsEqualTo(new PlaneDistanceWitness(2, new(1, 1, 0), new(1, 1, 2)));
    }

    [Test]
    public async Task Should_find_the_highest_absolute_plane_height_even_far_from_the_origin()
    {
        // cad-geom/plane_geom.rs::the_farthest_point_is_the_highest_off_the_plane_on_either_side.
        Point3d[] points = [new(30, 40, 5), new(0, 0, -8), new(500, 0, 1)];
        await Assert.That(PlaneDistanceQueries.TryGetFarthest(Xy, points, out var farthest)).IsTrue();
        await Assert.That(farthest).IsEqualTo(new PlaneDistanceWitness(8, default, points[1]));

        Point3d[] tied = [new(30, 0, 8), new(50, 0, -8)];
        await Assert.That(PlaneDistanceQueries.TryGetFarthest(Xy, tied, out farthest)).IsTrue();
        await Assert.That(farthest).IsEqualTo(new PlaneDistanceWitness(8, new(30, 0, 0), tied[0]));
    }

    [Test]
    public async Task Should_refuse_empty_and_nonfinite_geometry_even_after_finding_a_crossing()
    {
        var invalid = new Point3d(0, 0, double.NaN);
        var crossing = new Triangle3d(new(1, 1, -1), new(1, 1, 1), new(2, 2, 1));
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, [], out var gap)).IsFalse();
        await Assert.That(gap).IsEqualTo(default(PlaneDistanceWitness));
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, [crossing, new(invalid, invalid, invalid)], out gap)).IsFalse();
        await Assert.That(gap).IsEqualTo(default(PlaneDistanceWitness));
        await Assert.That(PlaneDistanceQueries.TryGetFarthest(Xy, [], out var farthest)).IsFalse();
        await Assert.That(PlaneDistanceQueries.TryGetFarthest(Xy, [new(0, 0, 1), invalid], out farthest)).IsFalse();
        await Assert.That(farthest).IsEqualTo(default(PlaneDistanceWitness));
        await Assert.That(PlaneDistanceQueries.TryGetGap(default, [crossing], out _)).IsFalse();
    }

    [Test]
    [Arguments(2d, 5d, 2d, 1)]
    [Arguments(-5d, -2d, 2d, -1)]
    [Arguments(-1d, 1d, 0d, 0)]
    public async Task Should_use_the_native_gap_and_side_of_a_connected_level_interval(double low, double high, double gap, int side)
    {
        await Assert.That(PlaneDistanceQueries.GetGapOfLevels(new(low, high))).IsEqualTo((gap, side));
    }

    [Test]
    public async Task Should_find_the_surface_witness_for_the_native_ball_gap_or_crossing()
    {
        // cad-geom/plane_geom.rs::a_surface_is_searched_from_its_box.
        var above = new Point3d(7, 0, 20);
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, AroundBall(above), new(15, 25), Ball(above), out var nearest)).IsTrue();
        await Assert.That(nearest.Distance).IsEqualTo(15d).Within(1e-9);
        await Assert.That(nearest.PointOnShape.OffsetFrom(new(7, 0, 15)).Length).IsLessThan(1e-3);
        await Assert.That(nearest.PointOnPlane.Z).IsEqualTo(0d).Within(1e-9);
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, AroundBall(above), new(1, 25), Ball(above), out _)).IsFalse();

        var across = new Point3d(7, 0, 3);
        await Assert.That(PlaneDistanceQueries.TryGetGap(Xy, AroundBall(across), new(-2, 8), Ball(across), out var crossing)).IsTrue();
        await Assert.That(crossing.Distance).IsEqualTo(0d);
        await Assert.That(crossing.PointOnPlane).IsEqualTo(crossing.PointOnShape);
        await Assert.That(Math.Abs(crossing.PointOnShape.Z)).IsLessThanOrEqualTo(1e-7);
        await Assert.That(crossing.PointOnShape.OffsetFrom(across).Length).IsEqualTo(5d).Within(1e-7);
    }

    [Test]
    [Arguments(0d, -20d, 25d)]
    [Arguments(3d, 20000d, 20005d)]
    [Arguments(7d, 0d, 5d)]
    public async Task Should_find_the_farthest_actual_ball_surface_on_either_side_of_the_plane(double x, double z, double expected)
    {
        var center = new Point3d(x, 0, z);
        await Assert.That(PlaneDistanceQueries.TryGetFarthest(Xy, AroundBall(center), new(z - 5, z + 5), Ball(center),
            out var farthest)).IsTrue();
        await Assert.That(farthest.Distance).IsEqualTo(expected).Within(1e-6);
        await Assert.That(farthest.PointOnShape.OffsetFrom(center).Length).IsEqualTo(5d).Within(1e-6);
        await Assert.That(farthest.PointOnPlane.Z).IsEqualTo(0d).Within(1e-9);
        if (z == 0)
            await Assert.That(farthest.PointOnShape.Z).IsEqualTo(5d).Within(1e-6);
    }

    [Test]
    public async Task Should_measure_the_actual_boundaries_of_a_translated_box_and_sphere()
    {
        var box = Box(30, 40, 5, 10);
        await Assert.That(PlaneDistanceOperations.TryGetGap(box, Xy, out var gap)).IsTrue();
        await Assert.That(gap.Distance).IsEqualTo(5d).Within(1e-6);
        await Assert.That(gap.PointOnShape.X >= 30 - 1e-6 && gap.PointOnShape.X <= 40 + 1e-6).IsTrue();
        await Assert.That(gap.PointOnShape.Y >= 40 - 1e-6 && gap.PointOnShape.Y <= 50 + 1e-6).IsTrue();
        await Assert.That(gap.PointOnShape.Z).IsEqualTo(5d).Within(1e-6);
        await Assert.That(gap.PointOnPlane.Z).IsEqualTo(0d).Within(1e-9);
        await Assert.That(gap.PointOnPlane.X).IsEqualTo(gap.PointOnShape.X).Within(1e-9);
        await Assert.That(gap.PointOnPlane.Y).IsEqualTo(gap.PointOnShape.Y).Within(1e-9);
        await Assert.That(PlaneDistanceOperations.TryGetFarthest(box, Xy, out var farthest)).IsTrue();
        await Assert.That(farthest.Distance).IsEqualTo(15d).Within(1e-6);
        await Assert.That(farthest.PointOnShape.Z).IsEqualTo(15d).Within(1e-6);

        var center = new Point3d(7, 0, -20);
        var sphere = BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(7, 0, -20)), 5));
        await Assert.That(PlaneDistanceOperations.TryGetGap(sphere, Xy, out gap)).IsTrue();
        await Assert.That(gap.Distance).IsEqualTo(15d).Within(1e-6);
        await Assert.That(gap.PointOnShape.OffsetFrom(center).Length).IsEqualTo(5d).Within(1e-6);
        await Assert.That(PlaneDistanceOperations.TryGetFarthest(sphere, Xy, out farthest)).IsTrue();
        await Assert.That(farthest.Distance).IsEqualTo(25d).Within(1e-6);
        await Assert.That(farthest.PointOnShape.OffsetFrom(center).Length).IsEqualTo(5d).Within(1e-6);

        var crossingBox = Box(30, 40, -2, 4);
        await Assert.That(PlaneDistanceOperations.TryGetGap(crossingBox, Xy, out gap)).IsTrue();
        await Assert.That(gap.Distance).IsEqualTo(0d);
        await Assert.That(gap.PointOnShape.Z).IsEqualTo(0d).Within(1e-7);
        await Assert.That(gap.PointOnPlane).IsEqualTo(gap.PointOnShape);
    }

    [Test]
    public async Task Should_measure_each_material_region_without_a_fictitious_crossing()
    {
        var above = Box(30, 40, 2, 3);
        var below = Box(500, 0, -8, 5);
        var compound = BrepRecord.CreateMaterialCompound([above, below]).Record;
        await Assert.That(compound.GetMaterialRegionIndices().Length).IsEqualTo(2);
        await Assert.That(PlaneDistanceOperations.TryGetGap(compound, Xy, out var nearest)).IsTrue();
        await Assert.That(nearest.Distance).IsEqualTo(2d).Within(1e-6);
        await Assert.That(nearest.PointOnShape.Z).IsEqualTo(2d).Within(1e-6);
        await Assert.That(nearest.PointOnShape.X >= 30 - 1e-6 && nearest.PointOnShape.X <= 40 + 1e-6).IsTrue();
        await Assert.That(PlaneDistanceOperations.TryGetFarthest(compound, Xy, out var farthest)).IsTrue();
        await Assert.That(farthest.Distance).IsEqualTo(8d).Within(1e-6);
        await Assert.That(farthest.PointOnShape.Z).IsEqualTo(-8d).Within(1e-6);
        await Assert.That(farthest.PointOnShape.X >= 500 - 1e-6 && farthest.PointOnShape.X <= 510 + 1e-6).IsTrue();

        var tied = BrepRecord.CreateMaterialCompound([above, Box(500, 0, 2, 3)]).Record;
        await Assert.That(PlaneDistanceOperations.TryGetGap(tied, Xy, out nearest)).IsTrue();
        await Assert.That(nearest.PointOnShape.X >= 30 - 1e-6 && nearest.PointOnShape.X <= 40 + 1e-6).IsTrue();
        await Assert.That(PlaneDistanceOperations.TryGetFarthest(tied, Xy, out farthest)).IsTrue();
        await Assert.That(farthest.PointOnShape.X >= 30 - 1e-6 && farthest.PointOnShape.X <= 40 + 1e-6).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_selected_body_without_faces_for_the_exact_surface_measurement()
    {
        var first = new Point3d(30, 40, 5);
        var last = new Point3d(30, 50, 15);
        var body = new Brep([new(first), new(last)], [new(new LineSegment3d(first, last), new(0, 1), new(0), new(1))],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var wire = BrepConverter.ToRecord(body);
        await Assert.That(PlaneDistanceOperations.TryGetGap(wire, Xy, out _)).IsFalse();
        await Assert.That(PlaneDistanceOperations.TryGetFarthest(wire, Xy, out _)).IsFalse();
    }

    private static Triangle3d[] AsPoints(IEnumerable<Point3d> points) =>
        points.Select(point => new Triangle3d(point, point, point)).ToArray();

    private static Bounds3d AroundBall(Point3d center) =>
        new(center.Along(new(1, 1, 1), -5), center.Along(new(1, 1, 1), 5));

    private static Func<Point3d, Point3d?> Ball(Point3d center) =>
        query => query.OffsetFrom(center).TryNormalizeDirection(out var direction) ? center.Along(direction, 5) : null;

    private static BrepRecord Box(double x, double y, double z, double height) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, y, z)), 10, 10, height));
}
