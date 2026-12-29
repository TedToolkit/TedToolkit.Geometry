using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FaceBoundaryEndsTests
{
    [Test]
    public async Task Should_reach_the_exact_extrema_of_round_planar_rims(CancellationToken cancellationToken)
    {
        // doc/src/drawing/dimension_tests.rs::exact_face_dimensions_reach_the_extrema_of_round_planar_rims.
        var cylinder = BrepPrimitives.CreateCylinder(default, 5, 8);
        var portable = BrepConverter.ToRecord(cylinder);
        var caps = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => cylinder.GetFace(id).Surface.IsPlanar()).ToArray();
        await Assert.That(caps.Length).IsEqualTo(2);
        await Assert.That(caps.Select(id => cylinder.GetFace(id).Surface.ControlPoints[0].Z).Order().SequenceEqual(new[] { 0d, 8d })).IsTrue();
        var axis = new Vector3d(.6, .8, 0);
        foreach (var cap in caps)
        {
            var endpoints = cylinder.GetFaceBoundaryEnds([cap], axis, cancellationToken);
            await Assert.That(endpoints.HasValue).IsTrue();
            var (minimum, maximum) = endpoints.GetValueOrDefault();
            // Managed conic caps are planar spline supports, not explicitly authored plane entities.
            var z = cylinder.GetFace(cap).Surface.ControlPoints[0].Z;
            // This primitive retains rational circular spline edges. Their turning ranges bound the projected extrema.
            await Assert.That(Math.Abs(axis.Dot(minimum.OffsetFrom(default)) + 5)).IsLessThan(1e-8);
            await Assert.That(Math.Abs(axis.Dot(maximum.OffsetFrom(default)) - 5)).IsLessThan(1e-8);
            await Assert.That(Math.Abs(minimum.Z - z)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(maximum.Z - z)).IsLessThan(1e-12);
            var recordEnds = BrepOperations.GetFaceBoundaryEnds(portable, [cap, cap], axis, cancellationToken);
            await Assert.That(recordEnds.HasValue).IsTrue();
            await CheckPoint(recordEnds.GetValueOrDefault().Minimum, minimum);
            await CheckPoint(recordEnds.GetValueOrDefault().Maximum, maximum);
            // A tiny finite direction and a negative direction retain the same extrema and reverse their order.
            var reversed = cylinder.GetFaceBoundaryEnds([cap], new(-.6e-300, -.8e-300, 0), cancellationToken);
            await Assert.That(reversed.HasValue).IsTrue();
            await Assert.That(Math.Abs(axis.Dot(reversed.GetValueOrDefault().Minimum.OffsetFrom(default)) - 5)).IsLessThan(1e-8);
            await Assert.That(Math.Abs(axis.Dot(reversed.GetValueOrDefault().Maximum.OffsetFrom(default)) + 5)).IsLessThan(1e-8);
        }
        var axial = cylinder.GetFaceBoundaryEnds(caps, new(0, 0, 1e300), cancellationToken);
        await Assert.That(axial.HasValue).IsTrue();
        await Assert.That(Math.Abs(axial.GetValueOrDefault().Minimum.Z)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(axial.GetValueOrDefault().Maximum.Z - 8)).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_return_the_native_round_cap_points_from_analytic_circle_trims(CancellationToken cancellationToken)
    {
        foreach (var z in new[] { 0d, 8d })
        {
            var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity.Translate(new(0, 0, z)), 5);
            var record = BrepConverter.ToRecord(disk);
            var ends = BrepOperations.GetFaceBoundaryEnds(record, [new(0)], new(.6, .8, 0), cancellationToken);
            await Assert.That(ends.HasValue).IsTrue();
            await CheckPoint(ends.GetValueOrDefault().Minimum, new(-3, -4, z));
            await CheckPoint(ends.GetValueOrDefault().Maximum, new(3, 4, z));
        }
    }

    [Test]
    [Arguments(0d, 1d, 1e-14)]
    [Arguments(9007199254740992d, .6, .8)]
    public async Task Should_find_a_spline_turn_where_other_coordinates_or_translation_dominate(double x, double dx, double dy)
    {
        // curve/curve/turning.rs::a_spline_reaches_its_inner_projected_maximum.
        var curve = new BSplineCurve(2, [new(x, 0, 0), new(x, 1, 1), new(x, 0, 2)], [0, 0, 0, 1, 1, 1]);
        var (minimum, maximum) = CurveDirectionalEnds.Get(curve, new(0, 1), new(dx, dy, 0));
        await Assert.That(Math.Abs(minimum.Y)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(maximum.Y - .5)).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(1e308)]
    public async Task Should_find_the_backtracking_hermite_extremum_inside_the_edge(double x)
    {
        // curve/curve/turning.rs::a_backtracking_hermite_reaches_its_inner_projected_maximum.
        var curve = new HermiteCurve3d(new(x, 0, 0), new(0, 0, 4), new(x, 0, 1), new(0, 0, -2));
        var (minimum, maximum) = CurveDirectionalEnds.Get(curve, new(0, 1), new(1, 0, 1));
        await Assert.That(minimum).IsEqualTo(new Point3d(x, 0, 0));
        await Assert.That(Math.Abs(maximum.Z - 4d / 3)).IsLessThanOrEqualTo(4 * 2.2204460492503131e-16);
    }

    [Test]
    public async Task Should_retain_both_sides_of_an_isolated_pcurve_turn_in_the_original_parameter_clock()
    {
        var curve = new BSplineCurve(2, [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0)], [2, 2, 2, 6, 6, 6]);
        var stations = CurveDirectionalEnds.ReadMonotoneBreaks(curve, CancellationToken.None);
        await Assert.That(stations[0]).IsEqualTo(2d);
        await Assert.That(stations[^1]).IsEqualTo(6d);
        await Assert.That(stations.SequenceEqual(stations.Distinct().Order())).IsTrue();
        await Assert.That(stations.Any(t => t < 4 && t > 4 - 1e-6)).IsTrue();
        await Assert.That(stations.Any(t => t > 4 && t < 4 + 1e-6)).IsTrue();
        await Assert.That(Math.Abs(stations.Max(t => curve.Evaluate(t).Y) - .5)).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_measure_the_actual_spline_trim_and_not_its_control_polygon(CancellationToken cancellationToken)
    {
        var spline = new BSplineCurve(2, [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var sheet = BrepPrimitives.CreatePlanarFaces([spline, new LineSegment3d(new(2, 0, 0), default)],
            cancellationToken: cancellationToken);
        var body = BrepConverter.ToRecord(sheet);
        var extrema = BrepOperations.GetFaceBoundaryEnds(body, [new(0)], new(0, 1, 0), cancellationToken);
        await Assert.That(extrema.HasValue).IsTrue();
        await Assert.That(Math.Abs(extrema.GetValueOrDefault().Minimum.Y)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(extrema.GetValueOrDefault().Maximum.Y - .5)).IsLessThan(1e-12);
        var trimmed = CurveDirectionalEnds.Get(spline, new(.65, .85), new(0, 1, 0));
        await CheckPoint(trimmed.Maximum, spline.Evaluate(.65));
        await CheckPoint(trimmed.Minimum, spline.Evaluate(.85));
    }

    [Test]
    public async Task Should_preserve_hole_loops_and_deduplicate_selected_faces(CancellationToken cancellationToken)
    {
        var outer = new Circle3d(default, 5);
        var hole = new Circle3d(default, 2);
        var sheet = BrepPrimitives.CreatePlanarFaces([outer, hole], cancellationToken: cancellationToken);
        await Assert.That(sheet.Faces.Length).IsEqualTo(1);
        await Assert.That(sheet.GetFace(new(0)).Loops.Length).IsEqualTo(2);
        var endpoints = sheet.GetFaceBoundaryEnds([new(0), new(0)], new(.6, .8, 0), cancellationToken);
        await Assert.That(endpoints.HasValue).IsTrue();
        var direction = new Vector3d(.6, .8, 0);
        await Assert.That(Math.Abs(direction.Dot(endpoints.GetValueOrDefault().Minimum.OffsetFrom(default)) + 5)).IsLessThan(1e-8);
        await Assert.That(Math.Abs(direction.Dot(endpoints.GetValueOrDefault().Maximum.OffsetFrom(default)) - 5)).IsLessThan(1e-8);
        // A face with zero extent along its normal returns its first boundary point at both ends.
        var tied = sheet.GetFaceBoundaryEnds([new(0)], new(0, 0, 1), cancellationToken);
        await Assert.That(tied.HasValue).IsTrue();
        await Assert.That(tied.GetValueOrDefault().Minimum).IsEqualTo(tied.GetValueOrDefault().Maximum);

        // Making only the hole's spatial evaluator unsupported must refuse the whole boundary query.
        var holeId = sheet.GetLoop(sheet.GetFace(new(0)).Loops[1]).Edges[0].Edge;
        var edges = sheet.Edges.ToArray();
        var old = edges[holeId.Index];
        var composite = new CompositeCurve3d([new(old.Curve)]);
        edges[holeId.Index] = old with { Curve = composite, CurveLabel = null };
        var unsupportedHole = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), tolerance: sheet.Tolerance);
        await Assert.That(() => unsupportedHole.GetFaceBoundaryEnds([new(0)], direction)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_invalid_queries_and_preserve_empty_boundary_and_cancellation()
    {
        var body = BrepPrimitives.CreatePlanarCircle(default, 2);
        await Assert.That(body.GetFaceBoundaryEnds([], new(1, 0, 0))).IsNull();
        await Assert.That(() => body.GetFaceBoundaryEnds([new(0)], default)).Throws<ArgumentException>();
        await Assert.That(() => body.GetFaceBoundaryEnds([new(0)], new(double.NaN, 0, 0))).Throws<ArgumentException>();
        await Assert.That(() => body.GetFaceBoundaryEnds([new(body.Faces.Length)], new(1, 0, 0)))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.GetFaceBoundaryEnds([new(0)], new(1, 0, 0), new(true))).Throws<OperationCanceledException>();
        var composite = new CompositeCurve3d([new(new LineSegment3d(default, new(1, 0, 0)))]);
        await Assert.That(() => CurveDirectionalEnds.Get(composite, new(0, 1), new(1, 0, 0))).Throws<NotSupportedException>();
        var signedWeight = new HomogeneousBSplineCurve(2,
            [new(new(0, 0, 0), 1), new(new(-.5, -1, 0), -1), new(new(1, 0, 0), 1)], [0, 0, 0, 1, 1, 1]);
        await Assert.That(() => CurveDirectionalEnds.Get(signedWeight, new(0, 1), new(0, 1, 0))).Throws<ArithmeticException>();
        var source = BrepConverter.ToRecord(body);
        await Assert.That(() => BrepOperations.GetFaceBoundaryEnds(source, [new(0)], new(1, 0, 0), new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_find_the_native_polynomial_peak_on_either_continued_end_span()
    {
        // turning.rs #17987. The end polynomial z = 2t - .8t² reaches 1.25 at t = 1.25.
        var right = new BSplineCurve(2, [default, new(1, 0, 1), new(2, 0, 1.2)], [0, 0, 0, 1, 1, 1]);
        var left = new BSplineCurve(2, [new(2, 0, 1.2), new(1, 0, 1), default], [0, 0, 0, 1, 1, 1]);
        var z = new Vector3d(0, 0, 1);
        await Assert.That(() => CurveDirectionalEnds.Get(right, new(0, 2), z)).Throws<ArgumentOutOfRangeException>();
        var a = CurveDirectionalEnds.Get(right, new(0, 2), z, continueEndSpans: true);
        var b = CurveDirectionalEnds.Get(left, new(-1, 1), z, continueEndSpans: true);
        await CheckPoint(a.Maximum, new(2.5, 0, 1.25));
        await CheckPoint(b.Maximum, new(2.5, 0, 1.25));
        var clipped = CurveDirectionalEnds.Get(right, new(1.5, 2), z, continueEndSpans: true);
        await CheckPoint(clipped.Maximum, right.EvaluateExtrapolated(1.5));
        await CheckPoint(clipped.Minimum, right.EvaluateExtrapolated(2));
    }

    [Test]
    public async Task Should_split_uncertain_continued_weights_and_reject_poles()
    {
        // turning.rs #17987. W = 1 - t + .3t² stays positive despite a negative blossom weight on [1,4].
        var spline = new BSplineCurve(2, [default, new(1, 0, 1), new(2, 0, 0)], [0, 0, 0, 1, 1, 1], [1, .5, .3]);
        var z = new Vector3d(0, 0, 1);
        foreach (var carrier in new ICurve3d[] { spline, HomogeneousBSplineCurve.FromCartesianCurve(spline) })
        {
            var ends = CurveDirectionalEnds.Get(carrier, new(0, 4), z, continueEndSpans: true);
            await Assert.That(Math.Abs(ends.Minimum.Z + 10.47722557505166)).IsLessThan(1e-10);
            await Assert.That(ends.Maximum.Z).IsGreaterThan(0d);
        }

        // W = 1 + 4t - 4t² changes sign just past 1.2. Even a constant projection must reject the pole.
        var pole = new BSplineCurve(2, [default, new(1, 0, 1), new(2, 0, 0)], [0, 0, 0, 1, 1, 1], [1, 3, 1]);
        var safe = CurveDirectionalEnds.Get(pole, new(0, 1.2), z, continueEndSpans: true);
        await Assert.That(safe.Minimum.Z).IsLessThan(0d);
        await Assert.That(() => CurveDirectionalEnds.Get(pole, new(0, 2), new(0, 1, 0), continueEndSpans: true))
            .Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_isolate_the_orthogonal_tangent_of_a_surface_trace_on_a_face(CancellationToken cancellationToken)
    {
        // The non-isoparametric diagonal (u,v) = (t,t) lifts to (t,t,t(1-t)).
        var support = new BSplineSurface(1, 1, [default, new(0, 1, 1), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var uv = new BSplineCurve(1, [default, new(1, 1, 0)], [0, 0, 1, 1]);
        var trace = new CurveOnSurface(support, uv);
        var ends = CurveDirectionalEnds.Get(trace, new(0, 1), new(0, 0, 1), cancellationToken);
        await CheckPoint(ends.Maximum, new(.5, .5, .25));
        await CheckPoint(ends.Minimum, default);
        var trimmed = CurveDirectionalEnds.Get(trace, new(.65, .9), new(0, 0, 1), cancellationToken);
        await CheckPoint(trimmed.Maximum, trace.Evaluate(.65));
        await CheckPoint(trimmed.Minimum, trace.Evaluate(.9));
        var spatial = new BSplineCurve(2, [default, new(.5, .5, .5), new(1, 1, 0)], [0, 0, 0, 1, 1, 1]);
        var sheet = BrepPrimitives.CreatePlanarFaces([spatial, new LineSegment3d(new(1, 1, 0), default)],
            cancellationToken: cancellationToken);
        var edges = sheet.Edges.ToArray();
        var index = Array.FindIndex(edges, edge => edge.Curve is BSplineCurve { Degree: 2 });
        await Assert.That(index >= 0).IsTrue();
        edges[index] = edges[index] with { Curve = trace, CurveLabel = null };
        var lifted = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), tolerance: sheet.Tolerance);
        var selected = lifted.GetFaceBoundaryEnds([new(0)], new(0, 0, 1), cancellationToken);
        await Assert.That(selected.HasValue).IsTrue();
        await CheckPoint(selected.GetValueOrDefault().Maximum, new(.5, .5, .25));
    }

    [Test]
    public async Task Should_isolate_regular_normal_offsets_and_projective_tangents_and_refuse_a_pole()
    {
        var basis = new BSplineCurve(2, [default, new(.5, 1, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var offset = new OffsetCurve3d(basis, new(0, 0, 1), .05);
        var projection = new ProjectedCurve3d(basis, PlaneProjection3d.Parallel(new(0, 0, 2), new(0, 0, 1)));
        var direction = new Vector3d(0, 1, 0);
        await CheckPoint(CurveDirectionalEnds.Get(projection, new(0, 1), direction).Maximum, new(.5, .5, 2));
        await CheckPoint(CurveDirectionalEnds.Get(offset, new(0, 1), direction).Maximum, new(.5, .45, 0));
        var crossing = new BSplineCurve(1, [new(1, 0, -1), new(1, 2, 1)], [0, 0, 1, 1]);
        var singular = new ProjectedCurve3d(crossing, PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default));
        await Assert.That(() => CurveDirectionalEnds.Get(singular, new(0, 1), direction)).Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_keep_the_right_offset_limit_at_a_corner_and_respect_the_left_trim()
    {
        var corner = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .5, 1, 1]);
        var offset = new OffsetCurve3d(corner, new(0, 0, 1), .1);
        var axis = new Vector3d(1, -.2, 0);
        var whole = CurveDirectionalEnds.Get(offset, new(0, 1), axis);
        await CheckPoint(whole.Maximum, new(1.1, 0, 0));
        var first = CurveDirectionalEnds.Get(offset, new(0, .5), axis);
        await CheckPoint(first.Maximum, new(1, -.1, 0));
        var second = CurveDirectionalEnds.Get(offset, new(.5, 1), axis);
        await CheckPoint(second.Maximum, new(1.1, 0, 0));
    }

    [Test]
    public async Task Should_preserve_the_active_clock_of_an_exact_volume_image()
    {
        var basis = new BSplineCurve(2, [default, new(.5, 1, 0), new(1, 0, 0)], [2, 2, 2, 6, 6, 6]);
        var carrier = new CurveInVolume3d(basis, new AffineVolume(Transform3d.Identity.Translate(new(1, 2, 3))));
        var ends = CurveDirectionalEnds.Get(carrier, new(3, 5), new(0, 1, 0));
        await CheckPoint(ends.Maximum, new(1.5, 2.5, 3));
        await CheckPoint(ends.Minimum, new(1.25, 2.375, 3));
    }

    [Test]
    public async Task Should_respect_the_clock_and_the_trim_of_open_conics()
    {
        var parabola = new Parabola3d(Frame3d.Identity, 2);
        var hyperbola = new Hyperbola3d(Frame3d.Identity, 3, 2);
        var span = new ParameterInterval(-1, 1);
        await CheckPoint(CurveDirectionalEnds.Get(parabola, span, new(1, .5, 0)).Minimum, parabola.Evaluate(-.5));
        await CheckPoint(CurveDirectionalEnds.Get(hyperbola, span, new(2, 1, 0)).Minimum,
            hyperbola.Evaluate(Math.Atanh(-1d / 3)));
        await CheckPoint(CurveDirectionalEnds.Get(hyperbola, new(.1, .75), new(2, 1, 0)).Minimum, hyperbola.Evaluate(.1));
    }

    [Test]
    [Arguments(true, false, 1.5)]
    [Arguments(true, true, 1.5)]
    [Arguments(false, true, 1.25)]
    public async Task Should_distinguish_raw_legacy_uv_from_an_extended_clipped_chart_on_portable_faces(
        bool stored, bool continued, double peak, CancellationToken cancellationToken)
    {
        // The stored parabola v=6t(1-t) on (u,0,v) passes beyond the last surface span.
        // A continued, clipped chart has a horizontal shelf at 1.25. Raw UV reaches 1.5.
        var support = new SplineSurfaceRecord(1, 1,
            [default, new(0, 0, 1), new(1, 0, 0), new(1, 0, 1)], [0, 0, 1, 1], [0, 0, 1, 1], []);
        var uv = new SplineCurveRecord(2, [default, new(.5, 3, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1], []);
        var trace = new CurveOnSurfaceRecord(support, uv, new(0, 0, 1, 1.25), ContinueEndSpans: continued, UseStoredUv: stored);
        var (body, index) = CreateParabolicSheet(cancellationToken);
        var edge = body.Edges[index] with { Curve = trace, CurveLabel = null };
        var authored = body with { Edges = body.Edges.SetItem(index, edge) };
        var ends = BrepOperations.GetFaceBoundaryEnds(authored, [new(0)], new(0, 0, 1), cancellationToken);
        await Assert.That(ends.HasValue).IsTrue();
        var result = ends.GetValueOrDefault();
        await Assert.That(Math.Abs(result.Minimum.Z)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(result.Maximum.Z - peak)).IsLessThan(1e-12);
        if (stored)
            await CheckPoint(result.Maximum, new(.5, 0, 1.5));
        await Assert.That(() => BrepOperations.GetFaceBoundaryEnds(authored, [new(0)], new(0, 0, 1), new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_certify_the_trimmed_uv_patch_on_either_side_of_a_full_knot(
        bool swap, bool upper, CancellationToken cancellationToken)
    {
        // The support jumps from X=2 to X=-1 at .5. The second UV span crosses that
        // cut, but only [0,1] belongs to this edge. Its lift is (t,0,6t(1-t)).
        var (body, index) = CreateParabolicSheet(cancellationToken);
        var start = upper ? .75 : 0;
        var uv = new SplineCurveRecord(2,
            [Clock(start, 0), Clock(start + .125, 3), Clock(start + .25, 0), Clock(.625, .5), Clock(upper ? .25 : 1, 1)],
            [0, 0, 0, 1, 1, 2, 2, 2], []);
        var support = CutSupport(swap);
        var trace = new CurveOnSurfaceRecord(support, uv, new(0, 0, 1, 1.25), UseStoredUv: true);
        var edge = body.Edges[index] with { Curve = trace, Start = 0, End = 1, CurveLabel = null };
        var authored = body with { Edges = body.Edges.SetItem(index, edge) };
        var ends = BrepOperations.GetFaceBoundaryEnds(authored, [new(0)], new(0, 0, 1), cancellationToken);
        await Assert.That(ends.HasValue).IsTrue();
        await CheckPoint(ends.GetValueOrDefault().Maximum, new(.5, 0, 1.5));
        await Assert.That(Math.Abs(ends.GetValueOrDefault().Minimum.Z)).IsLessThan(1e-12);

        Coordinate3 Clock(double x, double y) => swap ? new(y, x, 0) : new(x, y, 0);
    }

    [Test]
    public async Task Should_test_the_effective_trim_clock_before_excluding_a_support_jump_or_an_unmarked_extension(CancellationToken cancellationToken)
    {
        var (body, index) = CreateParabolicSheet(cancellationToken);
        var uv = new SplineCurveRecord(2, [default, new(.5, 3, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1], []);
        var support = CutSupport(false);
        var trace = new CurveOnSurfaceRecord(support, uv, new(0, 0, 1, 1.25), UseStoredUv: true);
        var edge = body.Edges[index] with { Curve = trace, CurveLabel = null };
        var authored = body with { Edges = body.Edges.SetItem(index, edge) };
        await Assert.That(() => BrepOperations.GetFaceBoundaryEnds(authored, [new(0)], new(0, 0, 1), cancellationToken))
            .Throws<NotSupportedException>();

        // The same clock clipped at U=.25 never reaches the jump. Stored-UV evaluation must not clip it.
        var limited = trace with { SurfaceDomain = new(0, 0, .25, 1.25), ContinueEndSpans = true, UseStoredUv = false };
        var safe = authored with { Edges = authored.Edges.SetItem(index, edge with { Curve = limited }) };
        var clipped = BrepOperations.GetFaceBoundaryEnds(safe, [new(0)], new(0, 0, 1), cancellationToken);
        await Assert.That(clipped.HasValue).IsTrue();
        await Assert.That(Math.Abs(clipped.GetValueOrDefault().Maximum.Z - 1.25)).IsLessThan(1e-12);
        var raw = safe with { Edges = safe.Edges.SetItem(index, edge with { Curve = limited with { UseStoredUv = true } }) };
        await Assert.That(() => BrepOperations.GetFaceBoundaryEnds(raw, [new(0)], new(0, 0, 1), cancellationToken))
            .Throws<NotSupportedException>();

        // Only traces carry a chart-continuation flag. A spline edge cannot widen its source clock.
        var outside = body.Edges[index] with { End = body.Edges[index].End + 1 };
        var invalid = body with { Edges = body.Edges.SetItem(index, outside) };
        await Assert.That(() => BrepOperations.GetFaceBoundaryEnds(invalid, [new(0)], new(0, 0, 1), cancellationToken))
            .Throws<ArgumentException>();
    }

    private static SplineSurfaceRecord CutSupport(bool swap) => swap
        ? new(1, 1, [default, new(2, 0, 0), new(-1, 0, 0), new(1, 0, 0),
            new(0, 0, 1), new(2, 0, 1), new(-1, 0, 1), new(1, 0, 1)],
            [0, 0, 1, 1], [0, 0, .5, .5, 1, 1], [])
        : new(1, 1, [default, new(0, 0, 1), new(2, 0, 0), new(2, 0, 1),
            new(-1, 0, 0), new(-1, 0, 1), new(1, 0, 0), new(1, 0, 1)],
            [0, 0, .5, .5, 1, 1], [0, 0, 1, 1], []);

    private static (BrepRecord Body, int Index) CreateParabolicSheet(CancellationToken cancellationToken)
    {
        var spatial = new BSplineCurve(2, [default, new(.5, 0, 3), new(1, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var sheet = BrepPrimitives.CreatePlanarFaces([spatial, new LineSegment3d(new(1, 0, 0), default)],
            cancellationToken: cancellationToken);
        var body = BrepConverter.ToRecord(sheet);
        var index = Enumerable.Range(0, body.Edges.Length).Single(i => body.Edges[i].Curve is SplineCurveRecord { Degree: 2 });
        return (body, index);
    }

    [Test]
    public async Task Should_keep_the_source_offset_side_when_a_reversed_edge_is_trimmed_again(CancellationToken cancellationToken)
    {
        // Source clock [0,4], reflection in [.25,3.25]. The peak at source 2 is at offset 1.5.
        var basis = new BSplineCurve(2, [default, new(.5, 1, 0), new(1, 0, 0)], [0, 0, 0, 4, 4, 4]);
        var offset = new OffsetCurve3d(basis, new(0, 0, 1), .05).Trim(new(.25, 3.25)).Reverse().Trim(new(1, 1.875));
        var axis = new Vector3d(0, 1, 0);
        var full = CurveDirectionalEnds.Get(offset, offset.Domain, axis, cancellationToken);
        await CheckPoint(full.Maximum, new(.5, .45, 0));
        var cut = CurveDirectionalEnds.Get(offset, new(1.625, 1.875), axis, cancellationToken);
        await CheckPoint(cut.Maximum, offset.Evaluate(1.625));
        await CheckPoint(cut.Minimum, offset.Evaluate(1.875));

        // Offset carriers are kernel geometry. The portable format has no offset record.
        var start = offset.Evaluate(offset.DomainStart);
        var end = offset.Evaluate(offset.DomainEnd);
        var spatial = new BSplineCurve(2, [start, new(.5, .45, 0), end], [0, 0, 0, 1, 1, 1]);
        var sheet = BrepPrimitives.CreatePlanarFaces([spatial, new LineSegment3d(end, start)],
            cancellationToken: cancellationToken);
        var edges = sheet.Edges.ToArray();
        var index = Array.FindIndex(edges, edge => edge.Curve is BSplineCurve { Degree: 2 });
        await Assert.That(index >= 0).IsTrue();
        edges[index] = edges[index] with { Curve = offset, Interval = offset.Domain, CurveLabel = null };
        var lifted = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), tolerance: sheet.Tolerance);
        var selected = lifted.GetFaceBoundaryEnds([new(0)], axis, cancellationToken);
        await Assert.That(selected.HasValue).IsTrue();
        await CheckPoint(selected.GetValueOrDefault().Maximum, new(.5, .45, 0));
    }

    [Test]
    public async Task Should_split_at_the_reflected_knot_and_keep_both_offset_limits()
    {
        var corner = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .25, 1, 1]);
        var offset = new OffsetCurve3d(corner, new(0, 0, 1), .1).Reverse();
        var axis = new Vector3d(1, -.2, 0);
        await CheckPoint(CurveDirectionalEnds.Get(offset, new(0, 1), axis).Maximum, new(1.1, 0, 0));
        await CheckPoint(CurveDirectionalEnds.Get(offset, new(.8, 1), axis).Maximum, new(.8, -.1, 0));
        await CheckPoint(CurveDirectionalEnds.Get(offset, new(.1, .75), axis).Maximum, new(1.1, 0, 0));
    }

    [Test]
    public async Task Should_follow_positive_homogeneous_weights_through_projection_and_offset()
    {
        // The numerator for Y is 4t(1-t), and W = 1 + 2t(1-t). Their quotient peaks at 2/3.
        var cartesian = new BSplineCurve(2, [default, new(.5, 1, 0), new(1, 0, 0)],
            [0, 0, 0, 1, 1, 1], [1, 2, 1]);
        var basis = HomogeneousBSplineCurve.FromCartesianCurve(cartesian);
        var plane = PlaneProjection3d.Perspective(new(0, 0, 2), new(0, 0, 1), new(0, 0, 10));
        var projected = new ProjectedCurve3d(basis, plane);
        var offset = new OffsetCurve3d(basis, new(0, 0, 1), .05).Reverse();
        var y = new Vector3d(0, 1, 0);
        var paper = CurveDirectionalEnds.Get(projected, new(0, 1), y);
        await CheckPoint(paper.Maximum, new(.4, 8d / 15, 2));
        await CheckPoint(paper.Minimum, new(0, 0, 2));
        var ridge = CurveDirectionalEnds.Get(offset, new(.25, .75), y);
        await CheckPoint(ridge.Maximum, new(.5, 2d / 3 - .05, 0));
        var clipped = CurveDirectionalEnds.Get(offset, new(.125, .25), y);
        await CheckPoint(clipped.Maximum, offset.Evaluate(.25));

        // A positive source span still needs a regular camera denominator.
        var throughEye = new BSplineCurve(1, [new(1, 0, -1), new(1, 2, 1)], [0, 0, 1, 1], [1, 3]);
        var camera = new ProjectedCurve3d(HomogeneousBSplineCurve.FromCartesianCurve(throughEye),
            PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default));
        await Assert.That(() => CurveDirectionalEnds.Get(camera, new(0, 1), y)).Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_reflect_a_weighted_join_and_keep_the_signed_carrier_guard()
    {
        var source = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .25, 1, 1], [1, 2, 1]);
        var basis = HomogeneousBSplineCurve.FromCartesianCurve(source);
        var offset = new OffsetCurve3d(basis, new(0, 0, 1), .1).Reverse();
        var axis = new Vector3d(1, -.2, 0);
        await CheckPoint(CurveDirectionalEnds.Get(offset, new(.25, 1), axis).Maximum, new(1.1, 0, 0));
        await CheckPoint(CurveDirectionalEnds.Get(offset, new(.8, 1), axis).Maximum, new(8d / 9, -.1, 0));

        var invalid = new HomogeneousBSplineCurve(2,
            [new(new(0, 0, 0), 1), new(new(-.5, -1, 0), -1), new(new(1, 0, 0), 1)], [0, 0, 0, 1, 1, 1]);
        var projected = new ProjectedCurve3d(invalid, PlaneProjection3d.Parallel(default, new(0, 0, 1)));
        await Assert.That(() => CurveDirectionalEnds.Get(projected, new(0, 1), axis)).Throws<ArithmeticException>();
        var guarded = new OffsetCurve3d(invalid, new(0, 0, 1), 0);
        await Assert.That(() => CurveDirectionalEnds.Get(guarded, new(0, 1), axis)).Throws<ArithmeticException>();
    }

    [Test]
    [Arguments(4d)]
    [Arguments(5d)]
    public async Task Should_walk_the_integer_polyline_stations_inside_the_spatial_trim(double peakX,
        CancellationToken cancellationToken)
    {
        // curve/from_parameters.rs:120 maps segment i to the linear spline span [i,i+1].
        // turning.rs:866 visits the two limits first, then strictly interior knots in order.
        var profile = new PolylineRecord([new(-1, 8, 0), new(1, -8, 0), new(peakX, -8, 0), new(3, -4, 0), new(5, 4, 0)]);
        var record = BottomTrim(profile, .5, 3.5);
        var vertical = BrepOperations.GetFaceBoundaryEnds(record, [new(0), new(0)], new(0, 1, 0), cancellationToken);
        await Assert.That(vertical.HasValue).IsTrue();
        // Stations 1 and 2 tie. Neither unused support endpoint at heights 8 and 4 participates.
        await CheckPoint(vertical.GetValueOrDefault().Minimum, new(1, -8, 0));
        await CheckPoint(vertical.GetValueOrDefault().Maximum, new(4, 1, 0));

        var sheet = BrepConverter.ToKernel(record);
        await Assert.That(sheet.GetEdge(new(0)).Curve is Polyline3d).IsTrue();
        var along = sheet.GetFaceBoundaryEnds([new(0)], new(1, 0, 0), cancellationToken);
        await Assert.That(along.HasValue).IsTrue();
        await CheckPoint(along.GetValueOrDefault().Minimum, default);
        // The right endpoint at 3.5 precedes the tied interior station at 2.
        // A strictly larger station must displace that endpoint.
        await CheckPoint(along.GetValueOrDefault().Maximum, peakX == 4 ? new(4, 0, 0) : new(5, -8, 0));
    }

    [Test]
    public async Task Should_keep_the_first_edge_witness_for_strict_projection_ties(CancellationToken cancellationToken)
    {
        // ops/src/measure.rs::face_boundary_ends uses ascending edge IDs and strict comparisons.
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 1);
        var span = sheet.GetFaceBoundaryEnds([new(0), new(0)], new(1, 0, 0), cancellationToken);
        await Assert.That(span.HasValue).IsTrue();
        await CheckPoint(span.GetValueOrDefault().Minimum, default);
        await CheckPoint(span.GetValueOrDefault().Maximum, new(4, 0, 0));
        var reversed = BrepOperations.GetFaceBoundaryEnds(BrepConverter.ToRecord(sheet), [new(0)],
            new(-1, 0, 0), cancellationToken);
        await Assert.That(reversed.HasValue).IsTrue();
        await CheckPoint(reversed.GetValueOrDefault().Minimum, new(4, 0, 0));
        await CheckPoint(reversed.GetValueOrDefault().Maximum, default);
    }

    [Test]
    public async Task Should_refuse_a_resolved_intersection_without_an_edge_form(CancellationToken cancellationToken)
    {
        // convert/src/brep.rs:587 rejects a traced edge even when its leader is evaluable.
        var record = BottomTrim(IntersectionOnXAxis(), 0, 1);
        var body = BrepConverter.ToKernel(record);
        var trace = (SurfaceIntersectionCurve3d)body.GetEdge(new(0)).Curve;
        await CheckPoint(trace.Evaluate(0), default);
        await CheckPoint(trace.Evaluate(1), new(4, 0, 0));
        var axis = new Vector3d(1, 0, 0);
        await Assert.That(() => body.GetFaceBoundaryEnds([new(0)], axis, cancellationToken)).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.GetFaceBoundaryEnds(record, [new(0)], axis, cancellationToken))
            .Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_apply_the_spline_clock_to_a_line_label_and_refuse_an_intersection_label(CancellationToken cancellationToken)
    {
        // convert/src/brep.rs:604 uses the authored form. The segment has clock [0,1],
        // while its degree-one form reaches the same endpoints at 4 and 6.
        var form = new SplineCurveRecord(1, [default, new(4, 0, 0)], [4, 4, 6, 6], []);
        var axis = new Vector3d(1, 0, 0);
        var line = BottomTrim(form, 4, 6, new SegmentRecord(default, new(4, 0, 0)));
        var span = BrepOperations.GetFaceBoundaryEnds(line, [new(0)], axis, cancellationToken);
        await Assert.That(span.HasValue).IsTrue();
        await CheckPoint(span.GetValueOrDefault().Minimum, default);
        await CheckPoint(span.GetValueOrDefault().Maximum, new(4, 0, 0));

        // cad-values/src/brep.rs:936 permits forms only on lines, circles and ellipses.
        var invalid = BottomTrim(form, 4, 6, IntersectionOnXAxis());
        await Assert.That(() => BrepOperations.GetFaceBoundaryEnds(invalid, [new(0)], axis, cancellationToken))
            .Throws<ArgumentException>();
    }

    private static SurfaceIntersectionCurveRecord IntersectionOnXAxis() => new(
        new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)),
        new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 0, 1)),
        new SegmentRecord(default, new(4, 0, 0)), 1e-7);

    private static BrepRecord BottomTrim(CurveRecord curve, double start, double end, CurveRecord? label = null)
    {
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 1));
        var edge = sheet.Edges[0] with { Curve = curve, Start = start, End = end, CurveLabel = label, NativeCarrier = null };
        return sheet with { Edges = sheet.Edges.SetItem(0, edge) };
    }

    private static async Task CheckPoint(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-8);
}
