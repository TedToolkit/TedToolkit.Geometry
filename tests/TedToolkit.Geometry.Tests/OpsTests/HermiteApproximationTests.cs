using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class HermiteApproximationTests
{
    private const double QuarterWeight = .7071067811865475244;

    [Test]
    [Arguments("line")]
    [Arguments("extended-line")]
    [Arguments("circle")]
    [Arguments("ellipse")]
    [Arguments("polyline")]
    [Arguments("quarter")]
    [Arguments("quarter-trimmed")]
    [Arguments("polynomial")]
    [Arguments("nonclamped")]
    public async Task Should_match_pinned_smooth_spans_rates_slack_and_endpoint_jets(string name)
    {
        var (curve, range) = ReadCase(name);
        var record = SheetReliefTests.RoundTrip(curve);
        var spans = HermiteApproximationOperations.GetSmoothSpans(record, range);
        var actual = new List<double> { spans.Length };
        foreach (var span in spans)
        {
            var (r1, r2, r3, r4) = span.DerivativeBounds;
            var domain = span.Parameters;
            actual.AddRange([domain.Min, domain.Max, r1, r2, r3, r4, span.PositionSlack]);
            await Assert.That(span.TryEvaluate(Math.BitDecrement(domain.Min), out _)).IsFalse();
            foreach (var parameter in new[] { domain.Min, domain.Midpoint, domain.Max })
            {
                await Assert.That(span.TryEvaluate(parameter, out var sample)).IsTrue();
                var (p, d) = sample;
                actual.AddRange([p.X, p.Y, p.Z, d.X, d.Y, d.Z]);
                await Assert.That(d.Length).IsLessThanOrEqualTo(r1 + 1e-12);
            }
        }
        var expected = (await Native())[$"sheet-hermite-{name}"];
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
        {
            var tolerance = i > 0 && (i - 1) % 25 == 6
                ? Math.Max(1e-26, 2e-9 * Math.Abs(expected[i]))
                : 1e-11 * Math.Max(1, Math.Abs(expected[i]));
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{name} value {i}");
        }

        if (name is "polyline" or "polynomial")
        {
            var joint = spans[0].Parameters.Max;
            await Assert.That(spans[0].TryEvaluate(joint, out var left)).IsTrue();
            await Assert.That(spans[1].TryEvaluate(joint, out var right)).IsTrue();
            await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsLessThan(1e-13);
            var jump = new Vector3d(left.Derivative.X - right.Derivative.X, left.Derivative.Y - right.Derivative.Y,
                left.Derivative.Z - right.Derivative.Z);
            await Assert.That(jump.Length).IsGreaterThan(1);
        }
    }

    [Test]
    public async Task Should_follow_a_rational_quarter_circle_and_its_mapped_curve_within_the_proven_bound()
    {
        var smooth = HermiteApproximationOperations.GetSmoothSpans(Quarter(), new(0, 1)).Single();
        var actual = new List<double>();
        foreach (var squared in new[] { false, true })
        {
            var map = squared ? new HermiteDerivativeBounds(2, 2, 0, 0) : new(1, 0, 0, 0);
            var fourth = HermiteCurveApproximation.GetCompositionFourthDerivativeBound(smooth.DerivativeBounds, map);
            double Bound(double width) => HermiteCurveApproximation.GetCubicErrorBound(width, fourth);
            await Assert.That(HermiteCurveApproximation.TryGetSubdivision(smooth.Parameters, 1e-5,
                span => Bound(span.Length), out var nodes)).IsTrue();
            if (!squared)
            {
                await Assert.That(nodes.Length).IsEqualTo(33);
                await Assert.That(Bound(1d / 32)).IsEqualTo(7.21e-7).Within(1e-9);
                await Assert.That(Bound(1d / 16)).IsGreaterThan(1e-5);
            }
            actual.AddRange([fourth, Bound(1d / 16), Bound(1d / 32), nodes.Length]);
            actual.AddRange(nodes);
            for (var i = 1; i < nodes.Length; i++)
            {
                var start = nodes[i - 1];
                var width = nodes[i] - start;
                var (first, firstRate) = Map(smooth, start, squared);
                var (last, lastRate) = Map(smooth, nodes[i], squared);
                var record = HermiteApproximationOperations.CreateCubic(first, firstRate, last, lastRate, width);
                var geometry = PlanarProfileConverter.ToKernel(record);
                foreach (var control in record.Controls)
                    actual.AddRange([control.X, control.Y]);
                for (var j = 1; j < 8; j++)
                {
                    var fraction = j / 8d;
                    var exact = EvaluateQuarter(start + fraction * width, squared);
                    var approximation = geometry.Evaluate(fraction);
                    await Assert.That(approximation.DistanceTo(exact)).IsLessThanOrEqualTo(Bound(width));
                    if (!squared)
                        await Assert.That(Math.Abs(approximation.OffsetFrom(default).Length - 1)).IsLessThanOrEqualTo(Bound(width));
                }
            }
        }
        await AssertParity("cubics", actual);
    }

    [Test]
    public async Task Should_match_pinned_refusals_for_unsupported_or_uncovered_spans()
    {
        CurveRecord trace = new SurfaceIntersectionCurveRecord(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)),
            new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 0, 1)), new SegmentRecord(default, new(1, 0, 0)), 1e-6);
        CurveRecord signed = new HomogeneousSplineCurveRecord(1, [new(new(1, 0, 0), 1), new(new(-1, -1, 0), -1)], [0, 0, 1, 1]);
        CurveRecord broken = new SplineCurveRecord(1, [default, new(1, 0, 0), new(3, 0, 0), new(4, 0, 0)], [0, 0, .5, .5, 1, 1], []);
        CurveRecord far = new SplineCurveRecord(1, [default, new(1e12 + 1, 0, 0)], [0, 0, 1, 1], []);
        (CurveRecord Curve, ParameterInterval Domain)[] cases = [(trace, new(0, 1)), (Quarter(), new(-.1, 1)),
            (signed, new(.1, .2)), (broken, new(0, 1)), (far, new(0, 1))];
        var actual = cases.Select(sample => HermiteApproximationOperations.GetSmoothSpans(sample.Curve, sample.Domain).IsEmpty ? 1d : 0d).ToList();
        await AssertParity("refusals", actual);
    }

    [Test]
    public async Task Should_match_pinned_ordered_bisection_and_subdivision_limits()
    {
        await Assert.That(HermiteCurveApproximation.TryGetSubdivision(new(0, 1), 0,
            span => span.Length <= (span.Max <= .5 ? .25 : .5) ? 0 : null, out var asymmetric)).IsTrue();
        await Assert.That(HermiteCurveApproximation.TryGetSubdivision(new(0, 1), Math.ScaleB(1, -14),
            span => span.Length, out var maximum)).IsTrue();
        var budgetRefusal = !HermiteCurveApproximation.TryGetSubdivision(new(0, 1), Math.ScaleB(1, -15), span => span.Length, out var refused);
        var precisionRefusal = !HermiteCurveApproximation.TryGetSubdivision(new(1, Math.BitIncrement(1)), 0, _ => null, out _);
        List<double> row = [asymmetric.Length, .. asymmetric, maximum.Length, maximum[8192], budgetRefusal ? 1 : 0, precisionRefusal ? 1 : 0];
        await AssertParity("subdivision", row);
        await Assert.That(refused.IsEmpty).IsTrue();
        await Assert.That(() => HermiteCurveApproximation.TryGetSubdivision(new(0, 1), 0, _ => null, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_preserve_finite_bounds_when_intermediate_products_overflow_or_underflow()
    {
        var bound = HermiteCurveApproximation.GetCubicErrorBound(1e-90, 1e300);
        await Assert.That(bound / (1e-60 / 384)).IsEqualTo(1).Within(1e-12);
        var composed = HermiteCurveApproximation.GetCompositionFourthDerivativeBound(new(1e150, 0, 0, 0), new(0, 0, 0, 1e-300));
        await Assert.That(composed / 1e300).IsEqualTo(1).Within(1e-12);
        await Assert.That(HermiteCurveApproximation.GetCompositionFourthDerivativeBound(new(2, 3, 4, 5), new(7, 11, 13, 17)))
            .IsEqualTo(1892).Within(1e-10);
        var circle = HermiteCurveApproximation.GetSmoothSpans(new Circle3d(Frame3d.Identity, 1e-200), new(0, 1)).Single();
        await Assert.That(circle.DerivativeBounds.Fourth / 1e-200).IsEqualTo(1).Within(1e-12);
    }

    private static (CurveRecord Curve, ParameterInterval Span) ReadCase(string name)
    {
        var line = new SegmentRecord(new(1, 2, 2), new(4, 6, 2));
        return name switch
        {
            "line" => (line, new(0, 1)),
            "extended-line" => (line, new(-.5, 1.5)),
            "circle" => (new CircleRecord(new(0, 3, 4), new(1, 0, 0), new(0, 1, 0), 2), new(-.25, 1)),
            "ellipse" => (new EllipseRecord(new(0, 3, 4), new(1, 0, 0), new(0, 1, 0), .75, 2.5), new(.2, Math.PI)),
            "polyline" => (new PolylineRecord([new(1, 0, 0), new(1, 4, 0), new(3, 4, 0), new(5, 4, 2)]), new(.25, 2.4)),
            "quarter" => (Quarter(), new(0, 1)),
            "quarter-trimmed" => (Quarter(), new(.125, .75)),
            "polynomial" => (new SplineCurveRecord(3,
                [default, new(1, 0, 0), new(2, .75, 0), new(3, 1, 0), new(3, 2, .5), new(4, 2, 2), new(5, 3, 2)],
                [0, 0, 0, 0, .5, .5, .5, 1, 1, 1, 1], []), new(.2, .9)),
            "nonclamped" => (new SplineCurveRecord(2, [default, new(2, 1, 1), new(4, 4, -1), new(6, 2, 1), new(8, 0, 0)],
                [0, 1, 2, 3, 4, 5, 6, 7], []), new(2.25, 4.75)),
            _ => throw new ArgumentException("Unknown Hermite test case.", nameof(name)),
        };
    }

    private static HomogeneousSplineCurveRecord Quarter() =>
        new(2, [new(new(1, 0, 0), 1), new(new(QuarterWeight, QuarterWeight, 0), QuarterWeight), new(new(0, 1, 0), 1)],
            [0, 0, 0, 1, 1, 1]);

    private static (Coordinate2 Point, Coordinate2 Derivative) Map(HermiteSmoothSpan smooth, double parameter, bool squared)
    {
        if (!smooth.TryEvaluate(parameter, out var sample))
            throw new InvalidOperationException("The smooth span did not evaluate.");
        var (p, d) = sample;
        return squared ? (new(p.X * p.X, p.Y * p.Y), new(2 * p.X * d.X, 2 * p.Y * d.Y)) : (new(p.X, p.Y), new(d.X, d.Y));
    }

    private static Point2d EvaluateQuarter(double t, bool squared)
    {
        var left = (1 - t) * (1 - t);
        var right = t * t;
        var middle = 2 * t * (1 - t) * QuarterWeight;
        var weight = left + middle + right;
        var x = (left + middle) / weight;
        var y = (right + middle) / weight;
        return squared ? new(x * x, y * y) : new(x, y);
    }

    private static async Task AssertParity(string name, List<double> actual)
    {
        var expected = (await Native())[$"sheet-hermite-{name}"];
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-11 * Math.Max(1, Math.Abs(expected[i]))).Because($"{name} value {i}");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
