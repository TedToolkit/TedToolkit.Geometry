using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class TrimFluxTests
{
    [Test]
    public async Task Should_partition_polynomial_and_rational_trims_with_the_SolidCore_piece_limit()
    {
        var rust = await ReadRust();
        UvCurveRecord rational = new HomogeneousSplineCurve2dRecord(1, [new(default, 1), new(new(2, 2), 2), new(new(2, 0), 1)],
            [0, 0, 1, 2, 2]);
        UvCurveRecord periodic = new SplineCurve2dRecord(2, [new(0, 0), new(1, 1), new(2, 0), new(3, 1)], [-2, -1, 0, 1, 2, 3, 4]);
        (string Name, UvCurveRecord Curve, double Width, int Count)[] cases =
        [
            ("linear", Polynomial(2, 1), 1, 2),
            ("rational-linear", rational, .5, 4),
            ("cubic", Polynomial(3, 3), .5, 6),
            ("periodic", periodic, .5, 4),
            ("at-limit", Polynomial(32, 3), .5, 64),
            ("over-limit", Polynomial(40, 3), .625, 64),
        ];
        foreach (var (name, curve, width, count) in cases)
        {
            var intervals = UvCurveOperations.GetFluxIntervals(curve);
            var native = rust[name];
            await Assert.That(native[0]).IsEqualTo(1d).Because(name);
            await Assert.That(native.Length).IsEqualTo(1 + 2 * count).Because(name);
            await Assert.That(intervals.Length).IsEqualTo(count).Because(name);
            for (var i = 0; i < intervals.Length; i++)
            {
                await Assert.That(intervals[i]).IsEqualTo(new ParameterInterval(i * width, (i + 1) * width)).Because(name);
                await Assert.That(intervals[i]).IsEqualTo(new ParameterInterval(native[1 + 2 * i], native[2 + 2 * i])).Because(name);
            }
        }

        Action malformed = () => UvCurveOperations.GetFluxIntervals(new SplineCurve2dRecord(1, [default, new(1, 0)], [0, 1]));
        await Assert.That(malformed).Throws<ArgumentException>();
        await Assert.That(rust["malformed"].SequenceEqual(new double[] { 0 })).IsTrue();
    }

    [Test]
    public async Task Should_keep_positive_width_pieces_in_a_domain_one_float_step_wide()
    {
        const double a = 2;
        var b = Math.BitIncrement(a);
        var curve = new BSplineCurve2d(2, [new(0, 1), new(1, 2), new(2, 1)], [a, a, a, b, b, b]);
        var intervals = curve.GetFluxIntervals();
        await Assert.That(intervals.Length).IsEqualTo(1);
        await Assert.That(intervals[0]).IsEqualTo(new ParameterInterval(a, b));

        var shifted = new BSplineCurve2d(3, [default, new(1, 0), new(2, 0), new(3, 0), new(4, 0), new(5, 0)],
            [-7, -7, -7, -7, -5, 3, 4, 4, 4, 4]);
        ParameterInterval[] expected = [new(-7, -6), new(-6, -5), new(-5, -1), new(-1, 3), new(3, 3.5), new(3.5, 4)];
        await Assert.That(shifted.GetFluxIntervals().SequenceEqual(expected)).IsTrue();
    }

    [Test]
    public async Task Should_evaluate_only_finite_uv_jets_within_the_active_domain()
    {
        var rust = await ReadRust();
        var w = Math.Sqrt(.5);
        var quarter = UvCurveConverter.ToKernel(new HomogeneousSplineCurve2dRecord(2,
            [new(new(1, 0), 1), new(new(w, w), w), new(new(0, 1), 1)], [0, 0, 0, 1, 1, 1]));
        var line = UvCurveConverter.ToKernel(new SplineCurve2dRecord(1, [default, new(1, 0)], [0, 1, 2, 3]));
        await CompareJets("jet-quarter", quarter, rust);
        await CompareJets("jet-unclamped", line, rust);
        var left = quarter.EvaluateWithDerivative(0);
        var right = quarter.EvaluateWithDerivative(1);
        await Assert.That(left.Point).IsEqualTo(new Point2d(1, 0));
        await Assert.That(left.Derivative).IsEqualTo(new Vector2d(0, 2 * w));
        await Assert.That(right.Point).IsEqualTo(new Point2d(0, 1));
        await Assert.That(right.Derivative).IsEqualTo(new Vector2d(-2 * w, 0));
        await Assert.That(line.EvaluateWithDerivative(1.5)).IsEqualTo((new Point2d(.5, 0), new Vector2d(1, 0)));

        foreach (var (curve, parameter) in new[] { (quarter, -.1), (quarter, 1.1), (quarter, double.NaN), (line, 2.5) })
        {
            Action point = () => curve.Evaluate(parameter);
            Action derivative = () => curve.EvaluateWithDerivative(parameter);
            await Assert.That(point).Throws<ArgumentOutOfRangeException>();
            await Assert.That(derivative).Throws<ArgumentOutOfRangeException>();
        }
        Action nonfinite = () => UvCurveConverter.ToKernel(
            new SplineCurve2dRecord(1, [default, new(double.PositiveInfinity, 0)], [0, 0, 1, 1]));
        await Assert.That(nonfinite).Throws<ArgumentException>();
        var pole = new HomogeneousBSplineCurve2d(1, [new(new(1, 0), 1), new(new(1, 0), -1)], [0, 0, 1, 1]);
        Action singularPoint = () => pole.Evaluate(.5);
        Action singularDerivative = () => pole.EvaluateWithDerivative(.5);
        await Assert.That(singularPoint).Throws<ArithmeticException>();
        await Assert.That(singularDerivative).Throws<ArithmeticException>();
        // SolidCore's standalone point evaluator reports success for the nonfinite control case.
        double[] statuses = [0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0];
        await Assert.That(rust["jet-errors"].SequenceEqual(statuses)).IsTrue();
    }

    [Test]
    public async Task Should_integrate_a_disk_with_either_knot_aware_or_uniform_flux_intervals()
    {
        var (circle, _) = ConicSplineForm.Create(new Circle3d(default, 2), 0, Math.Tau);
        var dense = circle.InsertKnots(47);
        foreach (var (spline, count) in new[] { (circle, 8), (dense, 64) })
        {
            var record = new HomogeneousSplineCurve2dRecord(spline.Degree,
                [.. spline.ControlPoints.ToArray().Select(p => new HomogeneousCoordinate2(new(p.Numerator.X, p.Numerator.Y), p.Weight))],
                [.. spline.Knots]);
            var curve = UvCurveConverter.ToKernel(record);
            var intervals = UvCurveOperations.GetFluxIntervals(record);
            await Assert.That(intervals.Length).IsEqualTo(count);
            var area = IntegratePlanarArea(curve, intervals);
            await GeometryAssert.Close(area, 4 * Math.PI, "planar disk from its directed boundary");
        }
        var planarDisk = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2));
        await Assert.That(BrepOperations.Measure(planarDisk, 1e-8).SurfaceArea).IsEqualTo(4 * Math.PI).Within(2e-7);
    }

    private static async Task CompareJets(string name, ICurve2d curve, IReadOnlyDictionary<string, double[]> rust)
    {
        var r = rust[name];
        await Assert.That(r.Length).IsEqualTo(3 * 7);
        for (var i = 0; i < 3; i++)
        {
            var t = r[7 * i];
            var point = curve.Evaluate(t);
            var (uv, derivative) = curve.EvaluateWithDerivative(t);
            await Assert.That(uv).IsEqualTo(point);
            await GeometryAssert.Close(point.X, r[7 * i + 1], name);
            await GeometryAssert.Close(point.Y, r[7 * i + 2], name);
            double[] coordinates = [uv.X, uv.Y, derivative.X, derivative.Y];
            for (var j = 0; j < coordinates.Length; j++)
            {
                await GeometryAssert.Close(coordinates[j], r[7 * i + j + 3], name);
            }
        }
    }

    private static double IntegratePlanarArea(ICurve2d curve, ReadOnlySpan<ParameterInterval> intervals)
    {
        // On a unit-density plane, the strip primitive in V is V.
        var area = 0d;
        foreach (var interval in intervals)
            foreach (var node in GaussLegendreRule.GetNodes(24))
            {
                var sample = node.MapTo(interval.Min, interval.Max);
                var (uv, derivative) = curve.EvaluateWithDerivative(sample.Location);
                area -= sample.Weight * uv.Y * derivative.X;
            }
        return area;
    }

    private static SplineCurve2dRecord Polynomial(int spans, int degree) =>
        new(degree, [.. Enumerable.Range(0, spans + degree).Select(i => new Coordinate2(i, i % 2))],
            [.. Enumerable.Repeat(0d, degree), .. Enumerable.Range(0, spans + 1).Select(i => (double)i), .. Enumerable.Repeat((double)spans, degree)]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("trim_flux", "TEDTOOLKIT_TRIM_FLUX_SOLIDCORE_REFERENCE");
}
