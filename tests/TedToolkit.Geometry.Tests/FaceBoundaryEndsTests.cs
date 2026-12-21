using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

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

    private static async Task CheckPoint(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-8);
}
