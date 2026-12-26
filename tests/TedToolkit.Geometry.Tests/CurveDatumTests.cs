// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CurveDatumTests
{
    private static readonly Coordinate3 O = default;
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly SegmentRecord Line = new(new(0, 30, 20), new(40, 30, 20));
    private static readonly CircleRecord Circle = new(new(60, 0, 10), X, Y, 5);
    private static readonly EllipseRecord Ellipse = new(O, X, Y, 10, 4);
    private static readonly PolylineRecord Polyline = new([O, X, new(4, 0, 0)]);
    private static readonly SplineCurveRecord Symmetric = LongCubic(1);
    private static readonly SplineCurveRecord Asymmetric = Cubic(0, O, new(10, 25, 0), new(30, -5, 0), new(40, 10, 0));
    private const double Linear = 1e-5;

    [Test]
    public async Task Should_certify_line_hulls_and_read_exact_circle_labels()
    {
        var reference = await ReadReference();
        var body = Body(
            Bare(Line), Bare(new SegmentRecord(new(5, 5, 5), new(5, 5, 5))), Bare(Circle), Bare(Flat(0)), Bare(Flat(1e-7)),
            Bare(Flat(1e-3)), Bare(RationalLine(2)), Bare(RationalLine(0)), Bare(Polyline));
        var lines = new[] { "line-label", "line-degenerate", "line-circle", "line-spline", "line-hair",
            "line-off", "line-rational", "line-zero-weight", "line-polyline" };
        for (var edge = 0; edge < lines.Length; edge++)
        {
            var id = new BrepEdgeId(edge);
            await Compare(reference, lines[edge], () => Read(DatumOperations.GetEdgeLine(body, id)));
        }

        foreach (var (key, curve) in new (string, CurveRecord)[]
        {
            ("circle-label", Circle), ("circle-ellipse-spline", QuarterConic(10, 4)), ("circle-straight-spline", Flat(0)),
            ("circle-equal-ellipse-label", Ellipse with { YRadius = 10 }), ("circle-zero-radius", Circle with { Radius = 0 }),
        })
            await Compare(reference, key, () => Read(DatumOperations.GetCurveCircle(curve)));
    }

    [Test]
    public async Task Should_locate_arc_length_on_analytic_polynomial_and_rational_curves()
    {
        var reference = await ReadReference();
        var rational = QuarterConic(10, 10);
        foreach (var (key, curve, start, end, fraction, exact) in new (string, CurveRecord, double, double, double, bool)[]
        {
            ("along-line", Line, .25, .75, .25, true), ("along-circle", Circle, 0, Math.PI / 2, 1d / 3, true),
            ("along-spline", Symmetric, 0, 1, .5, false), ("along-asymmetric", Asymmetric, 0, 1, .25, false),
            ("along-rational", rational, 0, 1, 1d / 3, false), ("along-ellipse", Ellipse, 0, Math.PI / 2, .5, false),
            ("along-polyline", Polyline, 0, 2, .75, false), ("along-start", rational, 0, 1, 0, false),
            ("along-end", Symmetric, 0, 1, 1, false), ("along-rational-end", rational, 0, 1, 1, false),
            ("along-long-10", LongCubic(10), 0, 1, .5, false), ("along-long-100", LongCubic(100), 0, 1, .5, false),
        })
        {
            CurveDatumLocation location;
            try
            {
                location = DatumOperations.GetPointAlongCurve(new(curve, start, end), fraction);
            }
            catch (DatumConstructionException error)
            {
                throw new InvalidOperationException($"{key}: {error.Reason}, reached {error.ReachedBound:G17}", error);
            }
            await CompareLocation(reference[key], location, key, exact);
        }

        var third = DatumOperations.GetPointAlongCurve(new(rational, 0, 1), 1d / 3);
        var exactThird = new Point3d(5 * Math.Sqrt(3), 5, 0);
        await Assert.That(third.Point.OffsetFrom(exactThird).Length).IsLessThanOrEqualTo(third.ErrorBound + 1e-13);
        foreach (var scale in new[] { 1, 10, 100 })
        {
            var middle = DatumOperations.GetPointAlongCurve(new(LongCubic(scale), 0, 1), .5);
            await Assert.That(middle.Point.OffsetFrom(new(20 * scale, 7.5 * scale, 0)).Length)
                .IsLessThanOrEqualTo(middle.ErrorBound);
        }
    }

    [Test]
    public async Task Should_certify_an_ellipse_interval_that_crosses_zero_angle()
    {
        var reference = await ReadReference();
        await Assert.That(reference["along-ellipse-across-zero"][0]).IsEqualTo(-7);
        var location = DatumOperations.GetPointAlongCurve(new(Ellipse, -.1, Math.PI / 2), .5);
        // The numeric station is an independent integral of hypot(10 sin(t), 4 cos(t)).
        var exact = new Point3d(5.886260553083112, 3.233621788675174, 0);
        await Assert.That(location.ErrorBound).IsLessThanOrEqualTo(Linear);
        await Assert.That(location.Point.OffsetFrom(exact).Length).IsLessThanOrEqualTo(location.ErrorBound + 1e-10);
    }

    [Test]
    public async Task Should_preserve_end_parameter_order_and_reject_unresolvable_stations()
    {
        var reference = await ReadReference();
        var coarse = Cubic(1e9, O, new(10, 1, 0), new(30, 9, 0), new(40, 16, 0));
        foreach (var (key, curve, start, end, fraction) in new (string, CurveRecord, double, double, double)[]
        {
            ("along-before", Line, 0, 1, -.1), ("along-after", Line, 0, 1, 1.1),
            ("along-nan", Line, 0, 1, double.NaN), ("along-infinity", Line, 0, 1, double.PositiveInfinity),
            ("along-reversed", Line, 1, 0, .5), ("along-coarse", coarse, 1e9, 1e9 + 1, .5),
        })
            await Compare(reference, key, () => Read(DatumOperations.GetPointAlongCurve(new(curve, start, end), fraction)));
    }

    [Test]
    public async Task Should_follow_connected_pieces_and_report_chain_failures()
    {
        var reference = await ReadReference();
        var first = new SegmentRecord(O, new(10, 0, 0));
        var arc = new CircleRecord(new(10, 10, 0), X, Y, 10);
        DatumCurveRecordSpan[] chain = [new(first, 0, 1), new(arc, -Math.PI / 2, 0)];
        foreach (var (key, fraction) in new[]
        {
            ("chain-start", 0d), ("chain-line", 5 / (10 + 5 * Math.PI)),
            ("chain-arc", (10 + 2.5 * Math.PI) / (10 + 5 * Math.PI)), ("chain-end", 1d),
        })
            await CompareLocation(reference[key], DatumOperations.GetPointAlongChain(chain, fraction), key, exact: false);

        await CompareLocation(reference["chain-corner"], DatumOperations.GetPointAlongChain(
            [new(first, 0, 1), new(new SegmentRecord(new(10, 0, 0), new(10, 10, 0)), 0, 1)], .5), "chain-corner", exact: false);
        await CompareLocation(reference["chain-asymmetric"], DatumOperations.GetPointAlongChain(
            [new(new SegmentRecord(new(-15, 0, 0), O), 0, 1), new(Asymmetric, 0, 1)], .75), "chain-asymmetric", exact: false);
        await Compare(reference, "chain-gap", () => Read(DatumOperations.GetPointAlongChain(
            [new(first, 0, 1), new(new SegmentRecord(new(10.01, 0, 0), new(20, 0, 0)), 0, 1)], .75)));
        await Compare(reference, "chain-short", () => Read(DatumOperations.GetPointAlongChain(
            [new(new SegmentRecord(O, new(2e-6, 0, 0)), 0, 1),
                new(new SegmentRecord(new(2e-6, 0, 0), new(4e-6, 0, 0)), 0, 1)], .5)));
        await Compare(reference, "chain-empty", () => Read(DatumOperations.GetPointAlongChain([], .5)));
    }

    // geom/datum/curve/tests.rs::a_chain_too_short_or_too_fine_is_refused_by_variant.
    // The archived chain-floor query at 1e-9 now succeeds under the Simpson enclosure.
    [Test]
    public async Task Should_certify_the_chain_at_one_nanounit_and_report_its_floor_at_a_tenth()
    {
        var cubic = CurveConverter.ToKernel(Symmetric);
        DatumCurveSpan[] pieces = [new(new LineSegment3d(new(-40, 0, 0), default), 0, 1), new(cubic, 0, 1)];
        var located = DatumCurveQueries.GetPointAtFraction(pieces, .75, new DatumTolerances(1e-9, 50));
        var expected = IndependentChainStation();
        await Assert.That(located.ErrorBound).IsLessThanOrEqualTo(1e-9);
        await Assert.That(located.Point.OffsetFrom(expected).Length + 1e-13).IsLessThanOrEqualTo(located.ErrorBound);

        const double fine = 1e-10;
        var status = CurveLength.ReadLengthBounds(cubic, new(0, 1), fine / 8, out var bracket);
        await Assert.That(status).IsEqualTo(CurveLength.LengthBoundsStatus.WiderThanRequested);
        var half = .5 * (bracket.Upper - bracket.Lower);
        await Assert.That(half + .75 * half).IsGreaterThan(fine);
        var refused = await Assert.That(() => DatumCurveQueries.GetPointAtFraction(pieces, .75, new DatumTolerances(fine, 50)))
            .Throws<DatumConstructionException>();
        await Assert.That(refused?.Reason).IsEqualTo(DatumFailure.LengthBelowFloor);
        await Assert.That(refused?.RequestedAccuracy ?? double.NaN).IsEqualTo(fine);
        await Assert.That(refused?.ReachedBound ?? double.NaN).IsGreaterThan(fine);
    }

    private static Point3d IndependentChainStation()
    {
        // Speed = 30 sqrt(2) sqrt(1 + 2t²(1-t)²). Integrate the binomial series
        // independently of spline subdivision and invert the prefix by bisection.
        var target = .75m * (40 + Length(1)) - 40;
        var low = 0m;
        var high = 1m;
        for (var i = 0; i < 56; i++)
        {
            var middle = (low + high) / 2;
            if (Length(middle) < target)
                low = middle;
            else
                high = middle;
        }
        var t = (low + high) / 2;
        return new((double)(t * (30 + t * (30 - 20 * t))), (double)(30 * t * (1 - t)), 0);

        static decimal Length(decimal t)
        {
            // I_k = integral of [s(1-s)]^k from 0 to t. Differentiate
            // (1-2s)[s(1-s)]^k to obtain the recurrence below. The expansion
            // argument is at most 1/8. The first omitted term bounds the arc-length
            // error by 30 sqrt(2) / 8^17, leaving under 1e-13 in position.
            var integral = t;
            var power = 1m;
            var coefficient = 1m;
            var sum = t;
            for (var k = 1; k <= 32; k++)
            {
                power *= t * (1 - t);
                integral = (k * integral - (1 - 2 * t) * power) / (4 * k + 2);
                if (k % 2 != 0)
                    continue;
                var j = k / 2;
                coefficient = coefficient * (3 - 2 * j) / j;
                sum += coefficient * integral;
            }
            return 30 * 1.414213562373095048801688724m * sum;
        }
    }

    [Test]
    public async Task Should_map_modeled_conic_edges_to_their_analytic_parameter_ranges()
    {
        var reference = await ReadReference();
        var label = new CircleRecord(O, X, Y, 10);
        var body = Body(Bare(QuarterConic(10, 10)) with { CurveLabel = label, IsRayTraversalReversed = true },
            Bare(label) with { End = Math.Tau }, Bare(QuarterConic(10, 4)) with { CurveLabel = Ellipse });
        await Compare(reference, "edge-labeled-circle", () => Read(DatumOperations.GetEdgeCircle(body, new(0))));
        await Compare(reference, "edge-labeled-ellipse-circle", () => Read(DatumOperations.GetEdgeCircle(body, new(2))));
        await Compare(reference, "edge-invalid", () => Read(DatumOperations.GetEdgeCircle(body, new(9))));
        foreach (var (key, edge, fraction, exact) in new[]
        {
            ("edge-arc", 0, 1d / 3, true), ("edge-full", 1, .75, true), ("edge-ellipse", 2, .5, false),
        })
            await CompareLocation(reference[key], DatumOperations.GetPointAlongEdge(body, new(edge), fraction), key, exact);
    }

    private static SplineCurveRecord Cubic(double start, Coordinate3 a, Coordinate3 b, Coordinate3 c, Coordinate3 d) =>
        new(3, [a, b, c, d], [start, start, start, start, start + 1, start + 1, start + 1, start + 1], []);

    private static SplineCurveRecord Flat(double offset) =>
        Cubic(0, O, new(1, offset, 0), new(3, 0, 0), new(4, 0, 0));

    private static SplineCurveRecord LongCubic(double scale) =>
        Cubic(0, O, new(10 * scale, 10 * scale, 0), new(30 * scale, 10 * scale, 0), new(40 * scale, 0, 0));

    private static HomogeneousSplineCurveRecord RationalLine(double weight) =>
        new(3, [new(O, 1), new(new(weight, 0, 0), weight), new(new(6, 0, 0), 2), new(new(4, 0, 0), 1)],
            [0, 0, 0, 0, 1, 1, 1, 1]);

    private static HomogeneousSplineCurveRecord QuarterConic(double x, double y)
    {
        var w = Math.Sqrt(.5);
        return new(2, [new(new(x, 0, 0), 1), new(new(x * w, y * w, 0), w), new(new(0, y, 0), 1)], [0, 0, 0, 1, 1, 1]);
    }

    private static EdgeRecord Bare(CurveRecord curve) => new(curve, 0, 1, null, null, false, null);

    private static BrepRecord Body(params EdgeRecord[] edges) => new(BrepRecord.CurrentVersion, [], [.. edges], [], [], [], []);

    private static double[] Read(Line3d line) =>
        [1, line.Origin.X, line.Origin.Y, line.Origin.Z, line.Direction.X, line.Direction.Y, line.Direction.Z];

    private static double[] Read(Circle3d circle) =>
        [1, circle.Center.X, circle.Center.Y, circle.Center.Z, circle.Frame.ZAxis.X, circle.Frame.ZAxis.Y, circle.Frame.ZAxis.Z, circle.Radius];

    private static double[] Read(CurveDatumLocation location) =>
        [1, location.Point.X, location.Point.Y, location.Point.Z, location.Tangent.X, location.Tangent.Y, location.Tangent.Z, location.ErrorBound];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("curve_datums", "TEDTOOLKIT_CURVE_DATUMS_REFERENCE");

    private static async Task Compare(IReadOnlyDictionary<string, double[]> reference, string key, Func<double[]> query)
    {
        double[] actual;
        try
        {
            actual = query();
        }
        catch (DatumConstructionException error)
        {
            actual = error.Reason switch
            {
                DatumFailure.NotStraight => error.Edge is { } lineEdge ? [-1, lineEdge.Index] : [-1],
                DatumFailure.NotCircular => error.Edge is { } circleEdge ? [-2, circleEdge.Index] : [-2],
                DatumFailure.NoDirection => [-3],
                DatumFailure.PastEnd => [-4, error.Fraction ?? double.NaN],
                DatumFailure.ChainNotConnected => [-5, error.AfterPiece ?? -1],
                DatumFailure.ArcLengthNotSolved => [-6],
                DatumFailure.LengthBelowFloor => [-7, error.RequestedAccuracy ?? double.NaN, error.ReachedBound ?? double.NaN],
                _ => throw new InvalidOperationException("Unexpected datum refusal.", error),
            };
        }
        catch (ArgumentException)
        {
            actual = [-8];
        }
        var expected = reference[key];
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var index = 0; index < expected.Length; index++)
        {
            if (index == 2 && expected[0] == -7)
                await Assert.That(actual[index]).IsGreaterThan(expected[1]).Because(key);
            else
                await Assert.That(actual[index]).IsEqualTo(expected[index]).Within(1e-12).Because(key);
        }
    }

    private static async Task CompareLocation(double[] expected, CurveDatumLocation actual, string key, bool exact)
    {
        await Assert.That(expected[0]).IsEqualTo(1).Because(key);
        var nativePoint = new Point3d(expected[1], expected[2], expected[3]);
        var nativeTangent = new Vector3d(expected[4], expected[5], expected[6]);
        await Assert.That(actual.Point.OffsetFrom(nativePoint).Length)
            .IsLessThanOrEqualTo(actual.ErrorBound + expected[7] + 1e-12).Because(key);
        await Assert.That(actual.Tangent.Subtract(nativeTangent).Length).IsLessThanOrEqualTo(exact ? 1e-12 : 2e-5).Because(key);
        await Assert.That(actual.Tangent.Length).IsEqualTo(1).Within(1e-12).Because(key);
        await Assert.That(actual.ErrorBound).IsGreaterThanOrEqualTo(0).And.IsLessThanOrEqualTo(Linear).Because(key);
        if (exact)
            await Assert.That(actual.ErrorBound).IsEqualTo(expected[7]).Within(1e-18).Because(key);
    }
}
