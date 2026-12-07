using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCurveGeometryTests
{
    private static readonly Point3d O = default;
    private static readonly Point3d X = new(1, 0, 0);
    private static readonly Point3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d Du = new(2, 0, .5);
    private static readonly Vector3d Dv = new(0, 3, .5);

    [Test]
    [Arguments("selection")]
    [Arguments("selection-scaled")]
    [Arguments("selection-swapped")]
    public async Task Should_preserve_native_oriented_selection_axes_under_extreme_parameter_scales(string name)
    {
        var native = await ReadNative();
        var (du, dv, direction) = name switch
        {
            "selection-scaled" => (Du.Scale(1e-240), Dv.Scale(1e240), new Vector2d(1, 0)),
            "selection-swapped" => (Dv, Du, new Vector2d(0, -1)),
            _ => (Du, Dv, new Vector2d(1, .25)),
        };
        await Assert.That(FormCurveGeometry3d.TryCreateSelectionFrame(O, du, dv, direction, out var frame)).IsTrue();
        await SplineSpaceTests.Match(Axes(frame), native[name], name);
        await Assert.That(Transform3d.AreProperFrameAxes(frame.XAxis, frame.YAxis, frame.ZAxis, 1e-12)).IsTrue();
    }

    [Test]
    public async Task Should_match_native_guides_transported_detail_and_boundary_station_tests()
    {
        var native = await ReadNative();
        await Assert.That(FormCurveGeometry3d.TryCreateGuideFrame(O, Du, Dv, out var original)).IsTrue();
        await Assert.That(FormCurveGeometry3d.TryCreateGuideFrame(O, Y.OffsetFrom(O), Z, out var moved)).IsTrue();
        await SplineSpaceTests.Match(Axes(original), native["guide"], "guide frame");
        var origin = new Point3d(12, 3, -4);
        var detail = new Vector3d(1, -5, 2);
        var result = FormCurveGeometry3d.TransportDetail(origin, detail, original, moved);
        await SplineSpaceTests.Match(Values(result), native["transport"], "transported detail");
        await Assert.That(Math.Abs(result.OffsetFrom(origin).Length - detail.Length)).IsLessThan(1e-13);
        await Assert.That(FormCurveGeometry3d.TryGetSegmentProximity(new(.4, 2, 0), new(O, X), out var distance)).IsTrue();
        await Assert.That(FormCurveGeometry3d.TryGetTransverseSine(Du, Dv, out var sine)).IsTrue();
        await SplineSpaceTests.Match([
            distance.Fraction, distance.Distance, sine, Du.Dot(X.OffsetFrom(O)),
            Flag(FormCurveGeometry3d.StationsAgree(O, new(1e-6, 0, 0), 1e-6)),
            .. Values(FormCurveGeometry3d.OrientWindingNormal(O, Z, [O, Y, new(1, 1, 0), X, O])),
            .. Values(FormCurveGeometry3d.ContinueControl(new(0, 0, 1), X, new(1, 1, 0))),
        ], native["stations"], "directed station geometry");
        await SplineSpaceTests.Match([
            Flag(!FormCurveGeometry3d.TryCreateSelectionFrame(O, new(1, 0, 0), new(1, 1e-10, 0), new(1, 0), out _)),
            Flag(!FormCurveGeometry3d.TryCreateSelectionFrame(O, new(1, 0, 0), new(0, 1, 0), default, out _)),
            Flag(!FormCurveGeometry3d.TryCreateSelectionFrame(O, Z, Z, out _)),
            Flag(!FormCurveGeometry3d.TryCreateGuideFrame(O, default, new(0, 1, 0), out _)),
            Flag(!FormCurveGeometry3d.TryGetSegmentDirection(new(1e-10, 0, 0), out _)),
            Flag(!FormCurveGeometry3d.TryGetSegmentProximity(X, new(O, new(1e-12, 0, 0)), out _)),
        ], native["frame-refusals"], "degenerate frames and stations");
    }

    [Test]
    public async Task Should_evaluate_native_placed_rational_stations_and_planar_wall_offsets()
    {
        var native = await ReadNative();
        var transform = Transform3d.CreateTranslation(new(4, -2, 3));
        var patch = new HomogeneousBSplineSurface(1, 1,
            [new(default, 1), new(new(0, 3, 0), 1), new(new(2, 0, 1), 1), new(new(4, 6, 2), 2)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(FormCurveGeometry3d.TryEvaluatePlacedStation(patch, new(.37, .61), transform, out var station)).IsTrue();
        await SplineSpaceTests.Match([
            .. Values(station), Flag(!FormCurveGeometry3d.TryEvaluatePlacedStation(patch, new(1.1, .5), transform, out _)),
            Flag(!FormCurveGeometry3d.TryEvaluatePlacedStation(patch, new(.4, double.NaN), transform, out _)),
        ], native["placed"], "placed surface evaluation");

        var first = Frame3d.Identity;
        var nearby = first.Translate(new(4, 2, 1e-14));
        var apart = first.Translate(new(4, 2, 1e-8));
        await Assert.That(FormCurveGeometry3d.TryGetCoplanarNormal([first, nearby], out var unit)).IsTrue();
        await Assert.That(FormCurveGeometry3d.TryGetWallOffsets(unit, -4, symmetric: true, out var symmetric)).IsTrue();
        await Assert.That(FormCurveGeometry3d.TryGetWallOffsets(unit, -4, symmetric: false, out var signed)).IsTrue();
        await SplineSpaceTests.Match([
            .. Values(unit), Flag(!FormCurveGeometry3d.TryGetCoplanarNormal([first, apart], out _)),
            .. Values(symmetric.First), .. Values(symmetric.Second), symmetric.SewingTolerance,
            .. Values(signed.First), .. Values(signed.Second), signed.SewingTolerance,
            Flag(!FormCurveGeometry3d.TryGetWallOffsets(unit, 1e-11, false, out _)),
        ], native["walls"], "signed wall offsets");
    }

    [Test]
    public async Task Should_match_exact_swept_trim_rows_with_native_budget_and_definition_weights()
    {
        var native = await ReadNative();
        var curve = new HomogeneousBSplineCurve(2, [new(default, 1), new(new(2, 3, 0), 2), new(new(4, 0, 0), 1)],
            [0, 0, 0, 1, 1, 1]);
        var source = (HomogeneousSplineCurveRecord)CurveConverter.ToRecord(curve);
        var work = 9;
        await Assert.That(FormCurveOperations.TryCreateSweptTrim(source, new(.25, .75), new(0, 0, 1), new(0, 0, 3), ref work,
            out var record)).IsTrue();
        var strip = (HomogeneousBSplineSurface)SurfaceConverter.ToKernel(record!);
        await SplineSpaceTests.Match([
            work, .. strip.KnotsV.ToArray(), .. strip.ControlPoints.ToArray().SelectMany(h => new[]
            {
                h.Numerator.X, h.Numerator.Y, h.Numerator.Z, h.Weight,
            }),
        ], native["swept-trim"], "trimmed control rows");
        var target = strip.Evaluate(.3, .47);
        await Assert.That(curve.TryEvaluate(.47, out var original)).IsTrue();
        await Assert.That(target.OffsetFrom(original.Along(Z, 1.6)).Length).IsLessThan(1e-13);
        work = 8;
        var insufficient = FormCurveGeometry3d.TryCreateSweptTrim(curve, new(.25, .75), Z, Z.Scale(3), ref work, out _);
        await SplineSpaceTests.Match([Flag(!insufficient), work], native["swept-budget"], "staged restriction budget");
        await Assert.That(FormCurveGeometry3d.TryGetRationalControlsInFrame(curve.ControlPoints, Transform3d.CreateTranslation(new(4, -2, 3)),
            out var points, out var weights)).IsTrue();
        await SplineSpaceTests.Match([.. points.SelectMany(Values), .. weights], native["rational-frame"], "definition-frame controls");
    }

    [Test]
    public async Task Should_detect_native_reversed_rim_phases_and_ordered_control_changes()
    {
        var native = await ReadNative();
        Coordinate3 x = new(1, 0, 0);
        Coordinate3 y = new(0, 1, 0);
        SegmentRecord[] first = [new(default, x), new(x, y), new(y, default)];
        SegmentRecord[] second = [new(y, x), new(x, default), new(default, y)];
        SegmentRecord[] repeated = [new(default, default), new(default, default), new(default, default)];
        var unique = FormCurveOperations.MatchReversedRimPhase(first, second, 1e-7, out var index);
        var missing = FormCurveOperations.MatchReversedRimPhase(first, first, 1e-7, out var none);
        var ambiguous = FormCurveOperations.MatchReversedRimPhase(repeated, repeated, 1e-7, out var multiple);
        var directions = FormCurveGeometry3d.MatchEndpointDirections(default, default, 0);
        await SplineSpaceTests.Match([(int)unique, index, (int)missing, none, (int)ambiguous, multiple,
            Flag(directions.Forward), Flag(directions.Reversed)], native["rims"], "reversed phase");
        Point3d[] saved = [O, X, Y, O];
        var current = saved.Select(point => new Point3d(12 + 2 * point.X, -10 + 2 * point.Y, 1)).ToArray();
        await SplineSpaceTests.Match([
            Flag(FormCurveGeometry3d.ControlsFollow(saved, current)),
            Flag(FormCurveGeometry3d.ControlsFollow(saved, current.Reverse().ToArray())),
            Flag(FormCurveGeometry3d.ContinuedControlAgrees(X, new(1, 1e-13, 0), 3)),
            Flag(FormCurveGeometry3d.ContinuedControlAgrees(X, new(1, 1e-8, 0), 3)),
        ], native["ordered-controls"], "ordered net");
    }

    [Test]
    public async Task Should_sample_native_rational_reverse_trims_and_keep_the_interior_knot()
    {
        var native = await ReadNative();
        var line = new HomogeneousBSplineCurve(1, [new(default, 1), new(new(2, 0, 0), 2)], [0, 0, 1, 1]);
        var portable = (HomogeneousSplineCurveRecord)CurveConverter.ToRecord(line);
        await Assert.That(FormCurveOperations.TrySampleByChordDeviation(portable, .75, .25, .001, 9, out var reversed)).IsTrue();
        await SplineSpaceTests.Match(reversed.SelectMany(point => new[] { point.X, point.Y, point.Z }).ToArray(),
            native["reverse-line"], "reversed rational line");
        await Assert.That(line.TrySampleByChordDeviation(.75, .25, .001, 9, out var stations)).IsTrue();
        await Assert.That(stations[0].Parameter).IsEqualTo(.75);
        await Assert.That(stations[^1].Parameter).IsEqualTo(.25);
        for (var i = 1; i < stations.Length; i++)
            await Assert.That(stations[i].Parameter).IsLessThan(stations[i - 1].Parameter);

        var bent = new HomogeneousBSplineCurve(1, [new(default, 1), new(new(1, 2, 0), 1), new(new(3, -1, 0), 1)],
            [0, 0, .27, 1, 1]);
        await Assert.That(bent.TrySampleByChordDeviation(0, 1, .001, 10, out var corners)).IsTrue();
        await SplineSpaceTests.Match(corners.SelectMany(station => Values(station.Point)).ToArray(), native["knot-stations"], "knot and baseline stations");
        await Assert.That(corners.Count(station => station.Parameter == .27)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_certify_both_cubic_lobes_and_refuse_discontinuous_or_over_budget_paths()
    {
        var native = await ReadNative();
        var lobes = new HomogeneousBSplineCurve(3,
            [new(default, 1), new(new(0, 10, 0), 1), new(new(1, -10, 0), 1), new(new(1, 0, 0), 1)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        await Assert.That(lobes.TrySampleByChordDeviation(0, 1, .001, 2048, out var stations)).IsTrue();
        await SplineSpaceTests.Match(stations.SelectMany(station => Values(station.Point)).ToArray(), native["lobes"], "two cubic lobes");
        await Assert.That(stations.Any(station => station.Point.Y > 2.5) && stations.Any(station => station.Point.Y < -2.5)).IsTrue();
        var maximum = 0d;
        var chord = 1;
        ICurve3d evaluator = lobes;
        for (var i = 0; i <= 2048; i++)
        {
            var t = i / 2048d;
            while (t > stations[chord].Parameter)
                chord++;
            var actual = evaluator.Evaluate(t);
            var segment = new LineSegment3d(stations[chord - 1].Point, stations[chord].Point);
            maximum = Math.Max(maximum, segment.ClosestPointTo(actual).Distance);
        }
        await Assert.That(maximum).IsLessThanOrEqualTo(.001);
        var broken = new HomogeneousBSplineCurve(1,
            [new(default, 1), new(new(1, 2, 0), 1), new(new(3, -1, 0), 1), new(new(4, 0, 0), 1)], [0, 0, .27, .27, 1, 1]);
        var zero = new HomogeneousBSplineCurve(1, [new(default, 1), new(new(2, 0, 0), 0)], [0, 0, 1, 1]);
        await SplineSpaceTests.Match([
            Flag(!lobes.TrySampleByChordDeviation(0, 1, .001, 9, out _)),
            Flag(!broken.TrySampleByChordDeviation(0, 1, .001, 30, out _)),
            Flag(!lobes.TrySampleByChordDeviation(0, 0, .001, 9, out _)),
            Flag(!zero.TrySampleByChordDeviation(0, 1, .001, 9, out _)),
        ], native["sample-refusals"], "unsafe sampling refusals");
    }

    private static double[] Axes(Frame3d frame) => [.. Values(frame.XAxis), .. Values(frame.YAxis), .. Values(frame.ZAxis)];
    private static double[] Values(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Values(Vector3d vector) => [vector.X, vector.Y, vector.Z];
    private static double Flag(bool value) => value ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_curve_geometry", "TEDTOOLKIT_FORM_CURVE_GEOMETRY_REFERENCE");
}
