namespace TedToolkit.Geometry.Tests;

// Adapts the authored placement3.rs tests and the segment admission cases of io/src/dxf3d.rs.
internal sealed class SpatialArcPlacementParityTests
{
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    public async Task Should_keep_a_default_normal_and_follow_the_arbitrary_axis_for_flipped_and_sideways_objects()
    {
        var point = new Point3d(1, 2, 5);
        await Assert.That(SpatialArcPlacement.ToWorld(point, Up)).IsEqualTo(point);
        await Assert.That(SpatialArcPlacement.ToWorld(point, default)).IsEqualTo(point);
        await Assert.That(SpatialArcPlacement.ToWorld(point, new(double.NaN, 0, 0))).IsEqualTo(point);
        await Assert.That(SpatialArcPlacement.ToWorld(point, new(0, 0, -1))).IsEqualTo(new Point3d(-1, 2, -5));
        await Assert.That(SpatialArcPlacement.ToWorld(new(1, 2, 3), new(1, 0, 0))).IsEqualTo(new Point3d(3, 1, 2));
    }

    [Test]
    public async Task Should_keep_the_elevation_through_the_arc_and_wrap_the_end_angle_through_zero()
    {
        var quarter = SpatialArcPlacement.ReadArc(new(1, 1, 5), 2, 0, 90, Up).Single();
        await Near(quarter.Start, new(3, 1, 5));
        var m = 1 + Math.Sqrt(2);
        await Near(quarter.Through, new(m, m, 5));
        await Near(quarter.End, new(1, 3, 5));

        var wrapped = SpatialArcPlacement.ReadArc(default, 1, 270, 90, Up).Single();
        await Near(wrapped.Through, new(1, 0, 0));
        var sideways = SpatialArcPlacement.ReadArc(new(1, 1, 5), 2, 0, 90, new(1, 0, 0)).Single();
        await Near(sideways.Through, new(5, m, m));
    }

    [Test]
    public async Task Should_split_full_turns_at_the_opposite_station_and_keep_a_partial_turn_whole()
    {
        var center = new Point3d(1, 2, 3);
        foreach (var (from, to) in new[] { (0d, 360d), (30d, 30d), (0d, 0d), (0d, 360d - 5e-10) })
        {
            var arcs = SpatialArcPlacement.ReadArc(center, 5, from, to, Up);
            await Assert.That(arcs.Length).IsEqualTo(2);
            await Assert.That(arcs[0].Through.HasValue && arcs[1].Through.HasValue).IsTrue();
            await Near(arcs[0].End, arcs[1].Start);
            await Near(arcs[1].End, arcs[0].Start);
            await Near(arcs[0].Start, new(2 * center.X - arcs[0].End.X, 2 * center.Y - arcs[0].End.Y, 3));
        }

        var partial = SpatialArcPlacement.ReadArc(center, 5, 0, 359, Up);
        await Assert.That(partial.Length).IsEqualTo(1);
        await Assert.That(partial[0].Through.HasValue).IsTrue();
        await Assert.That(SpatialArcPlacement.ReadArc(center, 1e-12, 0, 180, Up).Length).IsEqualTo(0);
        await Assert.That(SpatialArcPlacement.ReadArc(center, double.NaN, 0, 180, Up).Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_follow_the_signed_bulge_and_use_a_chord_for_an_unusable_curvature()
    {
        var a = new Point3d(0, 0, 5);
        var b = new Point3d(2, 0, 5);
        await Near(Bulge(1).Through, new(1, -1, 5));
        await Near(Bulge(-1).Through, new(1, 1, 5));
        await Near(Bulge(2).Through, new(1, -2, 5));
        await Near(Bulge(1, new(0, 0, -1)).Through, new(-1, -1, -5));
        await Assert.That(Bulge(1e-15) == new SpatialArcPiece(a, null, b)).IsTrue();
        await Assert.That(Bulge(0) == new SpatialArcPiece(a, null, b)).IsTrue();
        await Assert.That(Bulge(double.NaN) == new SpatialArcPiece(a, null, b)).IsTrue();
        await Assert.That(SpatialArcPlacement.ReadBulge(a, a, 1, Up).HasValue).IsFalse();
        var longEnd = new Point3d(100, 0, 0);
        await Assert.That(SpatialArcPlacement.ReadBulge(default, longEnd, 1e-8, Up) ==
            new SpatialArcPiece(default, null, longEnd)).IsTrue();
        await Assert.That(SpatialArcPlacement.ReadBulge(default, longEnd, .5, Up)?.Through.HasValue == true).IsTrue();

        SpatialArcPiece Bulge(double value, Vector3d normal = default) =>
            SpatialArcPlacement.ReadBulge(a, b, value, normal) ?? throw new InvalidOperationException();
    }

    [Test]
    public async Task Should_choose_a_chord_for_collinear_or_repeated_stations_and_omit_a_collapsed_run()
    {
        var a = new Point3d(0, 0, 0);
        var b = new Point3d(2, 0, 0);
        var chord = new SpatialArcPiece(a, null, b);
        await Assert.That(SpatialArcPlacement.ReadThroughPoints(a, new(1, 0, 0), b) == chord).IsTrue();
        await Assert.That(SpatialArcPlacement.ReadThroughPoints(a, a, b) == chord).IsTrue();
        await Assert.That(SpatialArcPlacement.ReadThroughPoints(a, new(1, 1, 0), b)?.Through.HasValue == true).IsTrue();
        await Assert.That(SpatialArcPlacement.ReadThroughPoints(a, b, a).HasValue).IsFalse();
        await Assert.That(SpatialArcPlacement.ReadThroughPoints(a, a, new(1e-12, 0, 0)).HasValue).IsFalse();
        await Assert.That(SpatialArcPlacement.GetExtentPoints(chord).Length).IsEqualTo(2);
        await Assert.That(SpatialArcPlacement.GetExtentPoints(new(a, a, b)).Length).IsEqualTo(3);
    }

    [Test]
    public async Task Should_bound_the_swept_arc_instead_of_only_its_three_stations()
    {
        var arc = SpatialArcPlacement.ReadArc(new(0, 0, 5), 10, 0, 270, Up).Single();
        var through = arc.Through ?? throw new InvalidOperationException();
        var stations = SpatialArcPlacement.GetXYBounds([arc.Start, through, arc.End]);
        await Assert.That(stations.Width < 19).IsTrue();
        var bounds = SpatialArcPlacement.GetXYBounds(SpatialArcPlacement.GetExtentPoints(arc));
        await Assert.That(bounds.Min.X).IsEqualTo(-10d).Within(1e-9);
        await Assert.That(bounds.Min.Y).IsEqualTo(-10d).Within(1e-9);
        await Assert.That(bounds.Max.X).IsEqualTo(10d).Within(1e-9);
        await Assert.That(bounds.Max.Y).IsEqualTo(10d).Within(1e-9);
        var shortArc = SpatialArcPlacement.ReadArc(default, 10, 10, 80, Up).Single();
        var cropped = SpatialArcPlacement.GetXYBounds(SpatialArcPlacement.GetExtentPoints(shortArc));
        await Assert.That(cropped.Max.Y < 10 && cropped.Min.X > 0).IsTrue();
        var tilted = SpatialArcPlacement.ReadArc(new(0, 0, 5), 10, 0, 270, new(1, 0, 0)).Single();
        var extents = SpatialArcPlacement.GetExtentPoints(tilted);
        await Assert.That(extents.Max(p => p.Z)).IsEqualTo(10d).Within(1e-9);
        await Assert.That(extents.Min(p => p.Z)).IsEqualTo(-10d).Within(1e-9);
    }

    [Test]
    public async Task Should_scale_elevation_while_pivot_and_translation_act_only_in_xy()
    {
        Point3d[] points = [new(100, 0, 1), new(110, 4, 3)];
        var bounds = SpatialArcPlacement.GetXYBounds(points);
        await Assert.That(bounds.Min).IsEqualTo(new Point2d(100, 0));
        await Assert.That(bounds.Max).IsEqualTo(new Point2d(110, 4));
        SpatialArcPlacement.Place(points, new(105, 2), 2, 0, default);
        await Assert.That(points[0]).IsEqualTo(new Point3d(-10, -4, 2));
        await Assert.That(points[1]).IsEqualTo(new Point3d(10, 4, 6));
        SpatialArcPlacement.Scale(points, .5);
        await Assert.That(points[0]).IsEqualTo(new Point3d(-5, -2, 1));
        await Assert.That(points[1]).IsEqualTo(new Point3d(5, 2, 3));
        SpatialArcPlacement.Place(points, default, 1, Math.PI * .5, new(3, 7));
        await Near(points[0], new(5, 2, 1));
        await Near(points[1], new(1, 12, 3));
        await Assert.That(SpatialArcPlacement.GetXYBounds([]).IsInitial).IsTrue();
    }

    private static async Task Near(Point3d? point, Point3d expected)
    {
        var actual = point ?? throw new InvalidOperationException("An arc station was expected.");
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-9);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-9);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-12);
    }
}
