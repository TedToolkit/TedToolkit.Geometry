namespace TedToolkit.Geometry.Tests;

internal sealed class BrepSpatialFaceTrimTests
{
    [Test]
    [Arguments("crossing", .2, .5, .8, .5, 2)]
    [Arguments("outer-enter", .02, .2, .5, .2, 1)]
    [Arguments("hole", .45, .48, .55, .55, 0)]
    [Arguments("hole-edge", .42, .4, .58, .4, 1)]
    public async Task Should_match_native_spatial_trimming_through_outer_and_inner_loops(string fixture, double x0, double y0,
        double x1, double y1, int count)
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var curve = IsCurveOnFaceTests.BowlCurve(x0, y0, x1, y1);
        var row = (await CurvatureSampleReference.Read())[$"face-spatial-trim-{fixture}"];

        var retained = body.GetFaceCurveTrimIntervals(new(0), curve, tolerance: 1e-6);

        await Assert.That(retained.Length).IsEqualTo(count);
        await Assert.That(retained.Length * 5).IsEqualTo(row.Length);
        for (var i = 0; i < retained.Length; i++)
        {
            var offset = i * 5;
            await Assert.That(retained[i].Min).IsEqualTo(2 + 4 * row[offset]).Within(1e-6);
            await Assert.That(retained[i].Max).IsEqualTo(2 + 4 * row[offset + 1]).Within(1e-6);
            var point = curve.Evaluate(retained[i].Midpoint);
            await Assert.That(point.OffsetFrom(new(row[offset + 2], row[offset + 3], row[offset + 4])).Length).IsLessThan(1e-6);
        }
    }

    [Test]
    public async Task Should_keep_only_the_coincident_span_when_the_curve_leaves_the_support()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var first = IsCurveOnFaceTests.BowlCurve(.16, .22, .65, .29);
        var spatial = new BSplineCurve(2, [.. first.ControlPoints, new(.665, .295, .61), new(.68, .3, .73)],
            [2, 2, 2, 4, 4, 6, 6, 6]);
        var reference = (await CurvatureSampleReference.Read())["face-spatial-trim-mixed"];

        var retained = body.GetFaceCurveTrimIntervals(new(0), spatial, tolerance: 1e-6);

        // The native midpoint is the coincident knot and the native interval includes the departing span.
        await Assert.That(reference.Take(2).SequenceEqual([0d, 1d])).IsTrue();
        await Assert.That(retained.Length).IsEqualTo(1);
        await Assert.That(retained[0]).IsEqualTo(new ParameterInterval(2, 4));
        var removedPoint = spatial.Evaluate(5);
        var support = body.GetFace(new(0)).Surface;
        await Assert.That(removedPoint.OffsetFrom(support.Evaluate(removedPoint.X, removedPoint.Y)).Length).IsGreaterThan(.01);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_clip_a_partial_plane_overlap_to_the_requested_range(bool rational)
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        ICurve3d curve = rational
            ? new HomogeneousBSplineCurve(1, [new(new(.2, .8, 0), 2), new(new(3, 1.6, 0), 4), new(new(1.64, .8, .4), 2)],
                [2, 2, 4, 6, 6])
            : new BSplineCurve(1, [new(.1, .4, 0), new(.75, .4, 0), new(.82, .4, .2)], [2, 2, 4, 6, 6]);

        var retained = body.GetFaceCurveTrimIntervals(new(0), curve, new(3, 5));

        await Assert.That(retained.Length).IsEqualTo(1);
        await Assert.That(retained[0]).IsEqualTo(new ParameterInterval(3, 4));
    }

    [Test]
    public async Task Should_keep_both_intervals_separate_at_a_positional_break()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var spline = BSplineCurve.FromControlNet(1, [new(.15, .3, 0), new(.25, .3, 0), new(.7, .3, 0), new(.8, .3, 0)],
            [2, 2, 4, 4, 6, 6]);

        var retained = body.GetFaceCurveTrimIntervals(new(0), spline);

        await Assert.That(retained.SequenceEqual([new ParameterInterval(2, 4), new(4, 6)])).IsTrue();
        await Assert.That(spline.Evaluate(4, SplineKnotSide.Left).OffsetFrom(spline.Evaluate(4)).Length).IsGreaterThan(.4);
    }

    [Test]
    public async Task Should_omit_isolated_contacts_and_stationary_curves()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var spatial = new LineSegment3d(new(.2, .2, -.4), new(.2, .2, 1));
        var stationary = new BSplineCurve(1, [new(.2, .2, .08), new(.2, .2, .08)], [0, 0, 1, 1]);
        var expected = (await CurvatureSampleReference.Read())["face-spatial-trim-transverse"];

        await Assert.That(expected.Length).IsEqualTo(0);
        await Assert.That(body.GetFaceCurveTrimIntervals(new(0), spatial).Length).IsEqualTo(0);
        await Assert.That(body.GetFaceCurveTrimIntervals(new(0), stationary).Length).IsEqualTo(0);
        await Assert.That(body.GetFaceCurveTrimIntervals(new(0), spatial, new(.5)).Length).IsEqualTo(0);
    }
}
