namespace TedToolkit.Geometry.Tests;

internal sealed class PlateContactQueriesTests
{
    private const double Tolerance = .001;
    private static readonly Vector3d Up = new(0, 0, 1);
    private static readonly Plane3d Receiving = new(new(0, 0, 6), Up);
    private static readonly Frame3d Frame = Frame3d.Identity.Translate(new(0, 0, 6));

    [Test]
    public async Task Should_classify_oriented_normals_and_check_signed_touch_levels()
    {
        await Assert.That(PlateContactQueries.GetBearing(Up, Up).Bearing).IsEqualTo(PlateFaceBearing.Same);
        await Assert.That(PlateContactQueries.GetBearing(Up, new(0, 0, -1)).Bearing).IsEqualTo(PlateFaceBearing.Opposite);
        var tilt = 5 * Math.PI / 180;
        var oblique = PlateContactQueries.GetBearing(Up, new(Math.Cos(tilt), 0, Math.Sin(tilt)));
        await Assert.That(oblique.Bearing).IsEqualTo(PlateFaceBearing.Oblique);
        await Assert.That(oblique.AngleRadians).IsEqualTo(85 * Math.PI / 180).Within(1e-12);
        var inside = 1e-6 - 1e-7;
        var outside = 1e-6 + 1e-7;
        await Assert.That(PlateContactQueries.GetBearing(Up, new(Math.Cos(inside), 0, Math.Sin(inside))).Bearing)
            .IsEqualTo(PlateFaceBearing.Square);
        await Assert.That(PlateContactQueries.GetBearing(Up, new(Math.Cos(outside), 0, Math.Sin(outside))).Bearing)
            .IsEqualTo(PlateFaceBearing.Oblique);

        await Assert.That(PlateContactQueries.GetTouchOffset(new(new(0, 0, 6.0005), new(0, 0, -1)), Receiving, Tolerance)!.Value)
            .IsEqualTo(.0005).Within(1e-12);
        await Assert.That(PlateContactQueries.GetTouchOffset(new(new(0, 0, 5.9995), new(0, 0, -1)), Receiving, Tolerance)!.Value)
            .IsEqualTo(-.0005).Within(1e-12);
        await Assert.That(PlateContactQueries.GetTouchOffset(new(new(0, 0, 6.002), new(0, 0, -1)), Receiving, Tolerance)).IsNull();
        await Assert.That(PlateContactQueries.GetTouchOffset(Receiving, Receiving, Tolerance)).IsNull();
        await Assert.That(() => PlateContactQueries.GetBearing(Up, new(0, 0, 2))).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_find_the_thin_pair_and_reject_square_posts_and_notched_strips()
    {
        var wall = Wall(140);
        var strip = TabSlotPlanner.CreateSlotOutline(new(20, 120), new(30, 36), 0);
        var found = PlateContactQueries.GetPlateFaces(wall, Frame, strip, Tolerance);
        await Assert.That(found.Status).IsEqualTo(PlateThicknessStatus.Found);
        await Assert.That(found.Faces!.Value.Upper.Normal).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(found.Faces.Value.Thickness).IsEqualTo(6);
        Array.Reverse(wall);
        await Assert.That(PlateContactQueries.GetPlateFaces(wall, Frame, strip, Tolerance)).IsEqualTo(found);

        var square = TabSlotPlanner.CreateSlotOutline(new(20, 6), new(30, 36), 0);
        await Assert.That(PlateContactQueries.GetPlateFaces(Wall(26), Frame, square, Tolerance).Status)
            .IsEqualTo(PlateThicknessStatus.Ambiguous);
        var notch = TabSlotPlanner.CreateSlotOutline(new(20, 120), new(31, 36), 0);
        await Assert.That(PlateContactQueries.GetPlateFaces(wall, Frame, notch, Tolerance).Status)
            .IsEqualTo(PlateThicknessStatus.NoPair);
        await Assert.That(() => PlateContactQueries.GetPlateFaces(wall, Up, Tolerance, _ => new(double.NaN, 1)))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_include_interior_arc_extrema_and_split_stretches_at_only_significant_defects()
    {
        var circle = new PlanarProfileRegion(new PlanarProfileLoop([new ProfileArc(new(2, 3), 1, .37, Math.Tau)]));
        await Assert.That(Frame3d.TryCreate(new(5, -4, 6), new(.6, .8, 0), new(-.8, .6, 0), out var rotated)).IsTrue();
        var extent = PlateContactQueries.GetStripExtent(circle, rotated, rotated.XAxis);
        var offset = rotated.XAxis.Dot(rotated.Origin.OffsetFrom(default));
        await Assert.That(extent.Min).IsEqualTo(offset + 1).Within(1e-12);
        await Assert.That(extent.Max).IsEqualTo(offset + 3).Within(1e-12);

        PlateStripDefect[] cuts = [new(new(75, 90), 6), new(new(70, 83), 6), new(new(35, 40), Tolerance)];
        var stretches = PlateContactQueries.GetStripStretches(new(20, 140), cuts, Tolerance);
        await Assert.That(stretches.Length).IsEqualTo(2);
        await Assert.That(stretches[0]).IsEqualTo(new ParameterInterval(20, 70));
        await Assert.That(stretches[1]).IsEqualTo(new ParameterInterval(90, 140));
    }

    [Test]
    public async Task Should_group_boundary_segments_of_a_notch_and_split_at_the_hole()
    {
        Point2d[] points = [new(0, 0), new(10, 0), new(10, 4), new(7, 4), new(7, 3), new(5, 3), new(5, 4), new(0, 4)];
        var outer = new PlanarProfileLoop(
            [.. Enumerable.Range(0, points.Length).Select(i => new ProfileLine(points[i], points[(i + 1) % points.Length]))]);
        var hole = new PlanarProfileLoop([new ProfileArc(new(3, 2), .5, 0, -Math.Tau)]);
        var run = PlateContactQueries.GetStripRun(Frame3d.Identity, new(default, new(0, -1, 0)));
        await Assert.That(run).IsEqualTo(new Vector2d(1, 0));
        var band = PlateContactQueries.GetStripBand(new(outer, [hole]), run, Tolerance);
        await Assert.That(band.Along).IsEqualTo(new ParameterInterval(0, 10));
        await Assert.That(band.Across).IsEqualTo(new ParameterInterval(0, 4));
        await Assert.That(band.Defects.Length).IsEqualTo(2);
        await Assert.That(band.Defects[0]).IsEqualTo(new PlateStripDefect(new(2.5, 3.5), 1));
        await Assert.That(band.Defects[1]).IsEqualTo(new PlateStripDefect(new(5, 7), 1));
        var stretches = PlateContactQueries.GetStripStretches(band.Along, band.Defects.AsSpan(), Tolerance);
        await Assert.That(stretches.Length).IsEqualTo(3);
        await Assert.That(stretches[0]).IsEqualTo(new ParameterInterval(0, 2.5));
        await Assert.That(stretches[1]).IsEqualTo(new ParameterInterval(3.5, 5));
        await Assert.That(stretches[2]).IsEqualTo(new ParameterInterval(7, 10));
    }

    private static Plane3d[] Wall(double farX) =>
    [
        new(new(20, 0, 0), new(-1, 0, 0)), new(new(farX, 0, 0), new(1, 0, 0)),
        new(new(0, 30, 0), new(0, -1, 0)), new(new(0, 36, 0), new(0, 1, 0)),
        new(new(0, 0, 6), new(0, 0, -1)), new(new(0, 0, 66), Up),
    ];
}
