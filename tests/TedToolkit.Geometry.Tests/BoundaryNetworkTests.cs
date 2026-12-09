using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BoundaryNetworkTests
{
    [Test]
    public async Task Should_measure_oriented_chain_spans_and_report_the_sharpest_joint()
    {
        var source = BoundaryNetworkCurve.FromChain([
            Piece(default, new(2, 0, 0)),
            Piece(new(2, 1, 0), new(2, 0, 0), reverse: true),
        ]);

        await Assert.That(source.Spline.DomainStart).IsEqualTo(0d);
        await Assert.That(source.Spline.DomainEnd).IsEqualTo(1d);
        await Assert.That(source.JointParameters.Length).IsEqualTo(1);
        await Assert.That(source.JointParameters[0]).IsEqualTo(2d / 3).Within(1e-12);
        await Assert.That(source.Spline.Knots.Contains(source.JointParameters[0])).IsTrue();
        await Assert.That(source.Spline.Evaluate(source.JointParameters[0])).IsEqualTo(new Point3d(2, 0, 0));
        await Assert.That(source.Spline.Evaluate(1)).IsEqualTo(new Point3d(2, 1, 0));
        await Assert.That(source.SharpestJoint.GetValueOrDefault().TurnRadians).IsEqualTo(Math.PI / 2).Within(1e-12);
        await Assert.That(source.GapBound).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_bound_the_join_change_and_refuse_a_chain_with_a_wider_gap()
    {
        var source = BoundaryNetworkCurve.FromChain([
            Piece(default, new(2, 0, 0)),
            Piece(new(2.0000005, 0, 0), new(2, 1, 0)),
        ]);

        await Assert.That(source.GapBound).IsGreaterThanOrEqualTo(2.0000005 - 2);
        await Assert.That(source.GapBound).IsLessThan(1e-6);
        await Assert.That(() => BoundaryNetworkCurve.FromChain([
            Piece(default, new(2, 0, 0)), Piece(new(2.000002, 0, 0), new(2, 1, 0)),
        ])).Throws<ArgumentException>();
        await Assert.That(() => BoundaryNetworkCurve.FromChain([Piece(default, new(1, 0, 0))], new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_follow_a_point_list_and_resample_a_long_wire_with_its_ends_intact()
    {
        var shortWire = BoundaryNetworkCurve.FromPoints([new(0, 0, 0), new(1e-12, 0, 0), new(2, 0, 0)]);
        var samples = Enumerable.Range(0, 481).Select(i => new Point3d(i * i / 480d, 3, 2)).ToArray();
        var longWire = BoundaryNetworkCurve.FromPoints(samples);

        await Assert.That(shortWire.Spline.Degree).IsEqualTo(1);
        await Assert.That(shortWire.Spline.Evaluate(.5)).IsEqualTo(new Point3d(1, 0, 0));
        await Assert.That(longWire.Spline.ControlPoints.Length).IsEqualTo(400);
        await Assert.That(longWire.Spline.Evaluate(0)).IsEqualTo(samples[0]);
        await Assert.That(longWire.Spline.Evaluate(1)).IsEqualTo(samples[^1]);
        await Assert.That(longWire.Spline.Evaluate(.5).X).IsEqualTo(240d).Within(1e-10);
        await Assert.That(() => BoundaryNetworkCurve.FromPoints([default, default])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_order_and_orient_mixed_sources_to_fit_a_rectangular_surface()
    {
        BoundaryNetworkCurve[] u = [Line(Plane(2, 2), Plane(0, 2)),
            BoundaryNetworkCurve.FromChain([Piece(Plane(0, 0), Plane(.4, 0)), Piece(Plane(.4000002, 0), Plane(2, 0))]),
            Line(Plane(2, 1), Plane(0, 1))];
        BoundaryNetworkCurve[] v = [Line(Plane(1, 0), Plane(1, 2)), Line(Plane(2, 2), Plane(2, 0)),
            Line(Plane(0, 0), Plane(0, 2))];
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5);

        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
        await Assert.That(fit.DeviationBound).IsGreaterThanOrEqualTo(u[1].GapBound);
        await Assert.That(fit.ParametersU.Length).IsEqualTo(3);
        await Assert.That(fit.ParametersV.Length).IsEqualTo(3);
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                await Assert.That(fit.Surface.Evaluate(fit.ParametersU[i], fit.ParametersV[j]).OffsetFrom(Plane(i, j)).Length)
                    .IsLessThanOrEqualTo(fit.DeviationBound);
        var tinyBudget = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-8))
            .Throws<GordonNetworkException>())!;
        await Assert.That(tinyBudget.Reason).IsEqualTo(GordonNetworkFailure.InsufficientTolerance);
    }

    [Test]
    public async Task Should_identify_a_missing_crossing_in_the_supplied_family()
    {
        BoundaryNetworkCurve[] u = [Line(Plane(0, 0), Plane(2, 0)), Line(Plane(0, 2), Plane(2, 2))];
        BoundaryNetworkCurve[] v = [Line(Plane(0, 0), Plane(0, 2)), Line(Plane(3, 0), Plane(3, 2))];
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.CrossingCount);
        await Assert.That(error.UCurveIndex.GetValueOrDefault()).IsEqualTo(0);
        await Assert.That(error.VCurveIndex.GetValueOrDefault()).IsEqualTo(1);
    }

    [Test]
    public async Task Should_move_near_crossings_to_the_midpoints_and_certify_the_whole_source_curves()
    {
        var (u, v) = NearCrossingFamilies();
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(u, v, .007, .004);

        await Assert.That(fit.WasRefitted).IsTrue();
        await Assert.That(fit.DeviationBound).IsGreaterThanOrEqualTo(.003);
        await Assert.That(fit.DeviationBound).IsLessThan(.004);
        for (var i = 0; i < 3; i++)
        {
            var height = i switch { 0 => .002, 1 => .001, _ => .003 };
            for (var j = 0; j < 3; j++)
            {
                var corner = fit.Surface.Evaluate(fit.ParametersU[i], fit.ParametersV[j]);
                await Assert.That(corner.OffsetFrom(new(i, j, height)).Length).IsLessThan(1e-9);
            }
        }
        await Assert.That(fit.Surface.Evaluate(.75, .25).OffsetFrom(new(1.5, .5, .002)).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_refuse_near_crossings_outside_one_of_the_two_tolerances()
    {
        var (u, v) = NearCrossingFamilies();
        var noCrossing = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(u, v, .0015, .004))
            .Throws<GordonNetworkException>())!;
        var outsideFit = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(u, v, .007, .0025))
            .Throws<GordonNetworkException>())!;

        await Assert.That(noCrossing.Reason).IsEqualTo(GordonNetworkFailure.CrossingCount);
        await Assert.That(outsideFit.Reason).IsEqualTo(GordonNetworkFailure.InsufficientTolerance);
        await Assert.That(outsideFit.DeviationBound.GetValueOrDefault()).IsGreaterThanOrEqualTo(.003);
    }

    [Test]
    public async Task Should_share_crossing_stations_between_curves_with_different_parameter_speeds()
    {
        var (u, v) = NearCrossingFamilies();
        var quadratic = BSplineCurve.FromControlNet(2, [new(0, 0, 0), new(.5, 0, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]);
        u[1] = BoundaryNetworkCurve.FromChain([new(quadratic, new(0, 1))]);
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(u, v, .007, .004);
        var expectedStation = (1 + (Math.Sqrt(5) - 1) * .5) / 3;

        await Assert.That(fit.ParametersU[1]).IsEqualTo(expectedStation).Within(1e-8);
        await Assert.That(fit.DeviationBound).IsGreaterThanOrEqualTo(.003);
        await Assert.That(fit.DeviationBound).IsLessThan(.004);
        for (var j = 0; j < 3; j++)
            await Assert.That(fit.Surface.Evaluate(fit.ParametersU[1], fit.ParametersV[j]).OffsetFrom(new(1, j, .001)).Length)
                .IsLessThan(1e-9);
    }

    [Test]
    [Arguments(true, 0d)]
    [Arguments(true, .4d)]
    [Arguments(false, 1d)]
    public async Task Should_keep_a_single_arched_transversal_at_an_end_or_in_the_interior(bool sectionsAlongU, double crossing)
    {
        BoundaryNetworkCurve[] sections = [Line(new(0, 2, 0), new(2, 2, 0)), Line(default, new(2, 0, 0))];
        var x = 2 * crossing;
        var arch = BSplineCurve.FromControlNet(2, [new(x, 0, 0), new(x, 1, 6), new(x, 2, 0)], [0, 0, 0, 1, 1, 1]);
        BoundaryNetworkCurve[] transversal = [BoundaryNetworkCurve.FromChain([new(arch, new(0, 1))])];
        var result = sectionsAlongU ? BSplineSurface.CreateBoundaryNetworkSurface(sections, transversal, 1e-6, 1e-5) :
            BSplineSurface.CreateBoundaryNetworkSurface(transversal, sections, 1e-6, 1e-5);
        var site = sectionsAlongU ? result.ParametersU : result.ParametersV;

        await Assert.That(site.Length).IsEqualTo(1);
        await Assert.That(site[0]).IsEqualTo(crossing).Within(1e-9);
        for (var i = 0; i <= 4; i++)
        {
            var t = i * .25;
            var actual = sectionsAlongU ? result.Surface.Evaluate(site[0], t) : result.Surface.Evaluate(t, site[0]);
            await Assert.That(actual.OffsetFrom(arch.Evaluate(t)).Length).IsLessThanOrEqualTo(result.DeviationBound);
        }
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_align_a_lone_transversal_through_sections_of_different_widths()
    {
        BoundaryNetworkCurve[] sections = [Line(default, new(2, 0, 0)), Line(new(0, 1, 3), new(3, 1, 3)),
            Line(new(0, 2, 0), new(4, 2, 0))];
        var arch = BSplineCurve.FromControlNet(2, [new(1, 0, 0), new(1, 1, 6), new(1, 2, 0)], [0, 0, 0, 1, 1, 1]);
        var cross = BoundaryNetworkCurve.FromChain([new(arch, new(0, 1))]);
        var result = BSplineSurface.CreateBoundaryNetworkSurface(sections, [cross], 1e-6, 1e-5);

        await Assert.That(result.ParametersU[0]).IsEqualTo(13d / 36).Within(1e-9);
        await Assert.That(result.ParametersV[1]).IsEqualTo(.5).Within(1e-9);
        var middleSite = result.ParametersV[1];
        await Assert.That(result.Surface.Evaluate(result.ParametersU[0], middleSite).OffsetFrom(new(1, 1, 3)).Length)
            .IsLessThanOrEqualTo(result.DeviationBound);
        await Assert.That(result.Surface.Evaluate(1, middleSite).OffsetFrom(new(3, 1, 3)).Length).IsLessThanOrEqualTo(result.DeviationBound);
    }

    [Test]
    public async Task Should_round_trip_an_arched_single_transversal_through_portable_records()
    {
        BoundaryNetworkCurveRecord[] sections = [new BoundaryNetworkCurveRecord.Points([default, new(2, 0, 0)]),
            new BoundaryNetworkCurveRecord.Points([new(0, 2, 0), new(2, 2, 0)])];
        var arch = BSplineCurve.FromControlNet(2, [new(.8, 0, 0), new(.8, 1, 6), new(.8, 2, 0)], [0, 0, 0, 1, 1, 1]);
        BoundaryNetworkCurveRecord[] transverse = [new BoundaryNetworkCurveRecord.Chain([new(CurveConverter.ToRecord(arch), new(0, 1))])];
        var loaded = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[][]>(JsonSerializer.Serialize(new[] { sections, transverse }))!;
        var result = SurfaceOperations.CreateBoundaryNetworkSurface(loaded[0], loaded[1], 1e-6, 1e-5);
        var surface = SurfaceConverter.ToKernel(result.Surface);

        await Assert.That(surface.Evaluate(.4, .5).OffsetFrom(new(.8, 1, 3)).Length).IsLessThanOrEqualTo(result.DeviationBound);
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    [Arguments(false, GordonNetworkFailure.CrossingOppositeEnds)]
    [Arguments(true, GordonNetworkFailure.CrossingEndAndInterior)]
    public async Task Should_refuse_a_single_transversal_at_inconsistent_section_locations(bool interior, GordonNetworkFailure reason)
    {
        var first = Line(default, new(2, 0, 0));
        var last = interior ? Line(new(-1, 2, 0), new(1, 2, 0)) : Line(new(-2, 2, 0), new(0, 2, 0));
        var cross = Line(default, new(0, 2, 0));
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([first, last], [cross], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(reason);
        await Assert.That(error.VCurveIndex.GetValueOrDefault(-1)).IsEqualTo(0);
    }

    private static (BoundaryNetworkCurve[] U, BoundaryNetworkCurve[] V) NearCrossingFamilies() =>
        ([Line(new(2, 2, 0), new(0, 2, 0)), Line(new(0, 0, 0), new(2, 0, 0)), Line(new(0, 1, 0), new(2, 1, 0))],
            [Line(new(1, 0, .002), new(1, 2, .002)), Line(new(0, 2, .004), new(0, 0, .004)),
                Line(new(2, 0, .006), new(2, 2, .006))]);

    [Test]
    public async Task Should_round_trip_a_portable_network_with_ordered_chain_pieces_and_point_sources()
    {
        var edge = CurveConverter.ToRecord(new LineSegment3d(Plane(2, 0), Plane(0, 0)));
        BoundaryNetworkCurveRecord[] u = [new BoundaryNetworkCurveRecord.Chain([new(edge, new(0, 1), IsReversed: true)]),
            Points(Plane(0, 2), Plane(2, 2))];
        BoundaryNetworkCurveRecord[] v = [Points(Plane(0, 0), Plane(0, 2)), Points(Plane(2, 0), Plane(2, 2))];
        var savedU = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[]>(JsonSerializer.Serialize(u))!;
        var savedV = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[]>(JsonSerializer.Serialize(v))!;
        var fit = SurfaceOperations.CreateBoundaryNetworkSurface(savedU, savedV, 1e-6, 1e-5);
        var surface = SurfaceConverter.ToKernel(fit.Surface);

        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
        await Assert.That(surface.Evaluate(.5, .5).OffsetFrom(Plane(1, 1)).Length).IsLessThanOrEqualTo(fit.DeviationBound);

        static BoundaryNetworkCurveRecord Points(Point3d start, Point3d end) => new BoundaryNetworkCurveRecord.Points([
            new(start.X, start.Y, start.Z), new(end.X, end.Y, end.Z),
        ]);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_loft_a_single_family_in_its_original_order_at_mean_chord_sites(bool alongU)
    {
        Point3d At(double s, double t) => alongU ? Plane(s, t) : Plane(t, s);
        BoundaryNetworkCurve[] sections = [Line(At(0, 0), At(2, 0)), Line(At(2, 1), At(0, 1)), Line(At(0, 3), At(2, 3))];
        var fit = alongU ? BSplineSurface.CreateBoundaryNetworkSurface(sections, [], 1e-6, 1e-5) :
            BSplineSurface.CreateBoundaryNetworkSurface([], sections, 1e-6, 1e-5);
        var across = alongU ? fit.ParametersV : fit.ParametersU;
        var sampled = alongU ? fit.Surface.Evaluate(.4, across[1]) : fit.Surface.Evaluate(across[1], .4);

        await Assert.That(across.Length).IsEqualTo(3);
        await Assert.That(across[1]).IsEqualTo(1d / 3).Within(1e-12);
        await Assert.That(sampled.OffsetFrom(At(.8, 1)).Length).IsLessThan(1e-9);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_round_trip_a_portable_collapsed_side_and_fit_the_triangular_loft()
    {
        BoundaryNetworkCurveRecord[] sources = [new BoundaryNetworkCurveRecord.Point(new(1, 0, 0)),
            new BoundaryNetworkCurveRecord.Points([new(0, 2, 0), new(2, 2, 0)])];
        var saved = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[]>(JsonSerializer.Serialize(sources))!;
        var fit = SurfaceOperations.CreateBoundaryNetworkSurface(saved, [], 1e-6, 1e-5);
        var surface = SurfaceConverter.ToKernel(fit.Surface);
        var apex = new Point3d(1, 0, 0);

        await Assert.That(surface.Evaluate(0, 0)).IsEqualTo(apex);
        await Assert.That(surface.Evaluate(1, 0)).IsEqualTo(apex);
        await Assert.That(surface.Evaluate(.25, .75).OffsetFrom(new(.625, 1.5, 0)).Length).IsLessThan(1e-10);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    [Arguments(true, 0d)]
    [Arguments(false, 0d)]
    [Arguments(true, .001d)]
    public async Task Should_fit_crossing_curves_that_share_one_collapsed_outer_side(bool apexAlongU, double gap)
    {
        var apex = new Point3d(1, 0, 0);
        var near = apex with { Z = gap };
        BoundaryNetworkCurve[] sides = [Line(new(0, 2, 0), new(2, 2, 0)), BoundaryNetworkCurve.FromPoint(apex)];
        BoundaryNetworkCurve[] transversals = [Line(near, new(0, 2, 0)), Line(new(1, 2, 0), near), Line(new(2, 2, 0), near)];
        var fit = apexAlongU ? BSplineSurface.CreateBoundaryNetworkSurface(sides, transversals, .004, .0025) :
            BSplineSurface.CreateBoundaryNetworkSurface(transversals, sides, .004, .0025);

        for (var i = 0; i <= 4; i++)
        {
            var t = i * .25;
            var atApex = apexAlongU ? fit.Surface.Evaluate(t, 0) : fit.Surface.Evaluate(0, t);
            var sample = apexAlongU ? fit.Surface.Evaluate(t, .75) : fit.Surface.Evaluate(.75, t);
            await Assert.That(atApex.OffsetFrom(apex).Length).IsLessThan(1e-10);
            await Assert.That(sample.OffsetFrom(new(.25 + 1.5 * t, 1.5, 0)).Length).IsLessThan(1e-9);
        }
        await Assert.That(fit.DeviationBound).IsGreaterThanOrEqualTo(gap);
        await Assert.That(fit.DeviationBound).IsLessThan(.0025);
    }

    [Test]
    public async Task Should_refuse_a_two_family_apex_between_regular_sections()
    {
        var apex = BoundaryNetworkCurve.FromPoint(default);
        BoundaryNetworkCurve[] u = [Line(new(-1, 1, 0), new(1, 1, 0)), apex, Line(new(-1, -1, 0), new(1, -1, 0))];
        BoundaryNetworkCurve[] v = [Line(new(-1, -1, 0), new(1, 1, 0)), Line(new(0, 1, 0), new(0, -1, 0)),
            Line(new(-1, 1, 0), new(1, -1, 0))];
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(u, v, 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;
        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.CollapsedSidePlacement);
        await Assert.That(error.UCurveIndex.GetValueOrDefault()).IsEqualTo(1);
    }

    [Test]
    public async Task Should_refuse_an_interior_apex_partial_end_meeting_or_coincident_sections()
    {
        var first = Line(new(0, 0, 0), new(2, 0, 0));
        var last = Line(new(0, 2, 0), new(2, 2, 0));
        var ownEnd = Line(new(0, 0, 0), new(2, 1, 0));
        var point = BoundaryNetworkCurve.FromPoint(new(1, 1, 0));
        var apex = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([first, point, last], [], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;
        var meeting = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([first, ownEnd, last], [], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;
        var duplicate = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([first, first], [], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;

        await Assert.That(apex.Reason).IsEqualTo(GordonNetworkFailure.CollapsedSidePlacement);
        await Assert.That(apex.UCurveIndex.GetValueOrDefault()).IsEqualTo(1);
        await Assert.That(meeting.Reason).IsEqualTo(GordonNetworkFailure.MeetingSectionEnds);
        await Assert.That(duplicate.Reason).IsEqualTo(GordonNetworkFailure.CoincidentSections);
    }

    /// <summary>Names both original neighbors in a one-family partial end meeting, as in native #17220.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_name_both_input_sections_that_meet_at_an_end(bool alongU)
    {
        var a = new Coordinate3(30, 0, 0);
        var b = new Coordinate3(0, 30, 0);
        var c = new Coordinate3(30, 15, 50);
        var arc = new BoundaryNetworkCurveRecord.Points([a,
            .. Enumerable.Range(1, 7).Select(i => new Coordinate3(30 * Math.Cos(i * Math.PI / 16), 30 * Math.Sin(i * Math.PI / 16), 0)),
            b]);
        var fromA = new BoundaryNetworkCurveRecord.Points([a, c]);
        var fromB = new BoundaryNetworkCurveRecord.Points([b, c]);
        var empty = Array.Empty<BoundaryNetworkCurveRecord>();
        (SplineSurfaceRecord Surface, double DeviationBound) Fit(BoundaryNetworkCurveRecord[] family) =>
            SurfaceOperations.CreateBoundaryNetworkSurface(alongU ? family : empty, alongU ? empty : family, 1e-6, 1e-5);

        var error = (await Assert.That(() => Fit([arc, fromA, fromB])).Throws<GordonNetworkException>())!;
        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.MeetingSectionEnds);
        await Assert.That(error.UCurveIndex).IsEqualTo(alongU ? 0 : (int?)null);
        await Assert.That(error.VCurveIndex).IsEqualTo(alongU ? (int?)null : 0);
        await Assert.That(error.MeetingCurveIndex).IsEqualTo(1);

        var fit = Fit([arc, fromA]);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
    }

    private static Point3d Plane(double x, double y) => new(x, y, 2 * x + 3 * y + 4);

    private static BoundaryNetworkCurve Line(Point3d start, Point3d end) => BoundaryNetworkCurve.FromPoints([start, end]);

    private static SurfaceBoundaryEdge Piece(Point3d start, Point3d end, bool reverse = false) =>
        new(new LineSegment3d(start, end), new(0, 1), reverse);
}
