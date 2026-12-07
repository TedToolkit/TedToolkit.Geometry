namespace TedToolkit.Geometry.Tests;

internal sealed class BezierGeometryTests
{
    private static readonly HomogeneousPoint3d[] Cubic =
        [new(default, 1), new(new(1, 2, 0), .5), new(new(3, 0, 1), -.25), new(new(4, 1, 2), 2)];

    [Test]
    public async Task Should_match_the_pinned_basis_rows_and_scalar_product()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var samples = native["bezier-basis"];
        var index = 0;
        foreach (var t in new[] { 0d, .19, .5, .81, 1 })
        {
            var sum = 0d;
            for (var i = 0; i <= 6; i++)
            {
                var value = Bezier.EvaluateBasis(6, i, t);
                await Assert.That(value).IsEqualTo(samples[index++]).Within(1e-14);
                sum += value;
            }
            await Assert.That(sum).IsEqualTo(1).Within(1e-14);
        }

        var band = new double[4];
        index = 0;
        for (var row = 0; row <= 5; row++)
        {
            var (first, count) = Bezier.WriteProductWeights(3, 2, row, band);
            await Assert.That(first).IsEqualTo(Math.Max(0, row - 2));
            await Assert.That(count).IsEqualTo(Math.Min(3, row) - first + 1);
            for (var i = 0; i < count; i++)
                await Assert.That(band[i]).IsEqualTo(native["bezier-weights"][index++]).Within(1e-14);
        }
        var left = new BSplineCurveFunction(1, [1, 1], [0, 0, 1, 1]);
        var right = new BSplineCurveFunction(1, [2, 4], [0, 0, 1, 1]);
        await Assert.That(left.Multiply(right).Coefficients.SequenceEqual(native["bezier-scalar-product"])).IsTrue();
        await Assert.That(Bezier.EvaluateBasis(2000, 1000, .5)).IsGreaterThan(.017);
        await Assert.That(() => Bezier.EvaluateBasis(3, 1, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Bezier.WriteProductWeights(3, 2, 2, new double[1])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_match_pinned_elevation_and_both_split_nets_for_signed_weights()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var elevated = Bezier.ElevateDegree(Cubic, 5);
        await CheckNet(elevated, native["bezier-elevated"]);
        var (a, b) = Bezier.Split(Cubic, .37);
        await CheckNet(a, native["bezier-split-left"]);
        await CheckNet(b, native["bezier-split-right"]);
        await Assert.That(a[^1]).IsEqualTo(b[0]);

        var source = MakeCurve(Cubic);
        var higher = MakeCurve(elevated);
        var left = MakeCurve(a);
        var right = MakeCurve(b);
        foreach (var t in new[] { 0d, .13, .3, .5, .79, 1 })
        {
            await Assert.That(Distance(higher.EvaluateHomogeneous(t), source.EvaluateHomogeneous(t))).IsLessThan(1e-13);
            await Assert.That(Distance(left.EvaluateHomogeneous(t), source.EvaluateHomogeneous(.37 * t))).IsLessThan(1e-13);
            await Assert.That(Distance(right.EvaluateHomogeneous(t), source.EvaluateHomogeneous(.37 + .63 * t))).IsLessThan(1e-13);
        }

        var (collapsed, retained) = Bezier.Split(Cubic, 0);
        await Assert.That(collapsed.All(point => point == Cubic[0])).IsTrue();
        await Assert.That(retained.SequenceEqual(Cubic)).IsTrue();
        var (unchanged, atEnd) = Bezier.Split(Cubic, 1);
        await Assert.That(unchanged.SequenceEqual(Cubic)).IsTrue();
        await Assert.That(atEnd.All(point => point == Cubic[^1])).IsTrue();
    }

    [Test]
    [Arguments("odd", false)]
    [Arguments("even", true)]
    public async Task Should_match_pinned_reduced_controls_and_the_homogeneous_error(string scenario, bool even)
    {
        HomogeneousPoint3d[] source = even ? [Cubic[0], Cubic[1], new(new(-1, 5, 2), -.75), Cubic[2], Cubic[3]] : Cubic;
        var (reduced, error) = Bezier.ReduceDegree(source);
        var native = (await LoftCircleMatchingTests.ReadNative())["bezier-reduce-" + scenario];
        await Assert.That(error).IsEqualTo(native[0]).Within(1e-13);
        await CheckNet(reduced, native, 1);
        var original = MakeCurve(source);
        var result = MakeCurve(reduced);
        var peak = even ? .5 : .5 * (1 - Math.Sqrt(1d / original.Degree));
        await Assert.That(Distance(original.EvaluateHomogeneous(peak), result.EvaluateHomogeneous(peak))).IsEqualTo(error).Within(1e-13);
        for (var i = 0; i <= 32; i++)
        {
            var t = i / 32d;
            await Assert.That(Distance(original.EvaluateHomogeneous(t), result.EvaluateHomogeneous(t))).IsLessThanOrEqualTo(error + 1e-13);
        }
    }

    [Test]
    [Arguments("start", CurveEnd.Start, -1d)]
    [Arguments("end", CurveEnd.End, 1d)]
    public async Task Should_match_pinned_continuation_and_endpoint_reflection(string scenario, CurveEnd end, double shift)
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var net = Bezier.Continue(Cubic, end);
        await CheckNet(net, native["bezier-continue-" + scenario]);
        await CheckNet(Bezier.ReflectInEndpoint(Cubic, end), native["bezier-reflect-" + scenario]);
        var continued = MakeCurve(net);
        foreach (var t in new[] { 0d, .19, .48, .79, 1 })
            await Assert.That(Distance(continued.EvaluateHomogeneous(t), EvaluateCubic(t + shift))).IsLessThan(1e-12);
        if (end == CurveEnd.End)
        {
            var high = Enumerable.Range(0, 18).Select(i => new HomogeneousPoint3d(new(i, i % 3, i % 5), 1)).ToArray();
            await CheckNet(Bezier.Continue(high, end), native["bezier-continue-high"], tolerance: 1e-8);
        }
    }

    [Test]
    [Arguments("u", SurfaceParameterAxis.U)]
    [Arguments("v", SurfaceParameterAxis.V)]
    public async Task Should_match_pinned_surface_strip_controls_and_preserve_the_transverse_knots(string scenario, SurfaceParameterAxis axis)
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var source = MakeStrip(axis == SurfaceParameterAxis.U);
        var continued = source.ContinueBezierStrip(axis, CurveEnd.End);
        var elevated = source.ElevateBezierDegree(axis, 3);
        var reflected = source.ReflectBezierStrip(axis, CurveEnd.Start);
        await CheckNet(continued.ControlPoints.ToArray(), native["bezier-strip-continue-" + scenario]);
        await CheckNet(elevated.ControlPoints.ToArray(), native["bezier-strip-elevate-" + scenario]);
        await CheckNet(reflected.ControlPoints.ToArray(), native["bezier-strip-reflect-" + scenario]);

        var alongU = axis == SurfaceParameterAxis.U;
        await Assert.That(alongU ? continued.DomainU : continued.DomainV).IsEqualTo((4d, 6d));
        var transverse = alongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        await Assert.That(() => source.ContinueBezierStrip(transverse, CurveEnd.End)).Throws<ArgumentException>();
        await Assert.That((alongU ? continued.KnotsV.SequenceEqual(source.KnotsV) : continued.KnotsU.SequenceEqual(source.KnotsU))).IsTrue();
        foreach (var t in new[] { 0d, .3, .48, .7, 1 })
        {
            var before = alongU ? source.EvaluateHomogeneous(4, t) : source.EvaluateHomogeneous(t, 4);
            var after = alongU ? continued.EvaluateHomogeneous(4, t) : continued.EvaluateHomogeneous(t, 4);
            await Assert.That(Distance(before, after)).IsLessThan(1e-13);
            var original = alongU ? source.EvaluateHomogeneous(3.12, t) : source.EvaluateHomogeneous(t, 3.12);
            var higher = alongU ? elevated.EvaluateHomogeneous(3.12, t) : elevated.EvaluateHomogeneous(t, 3.12);
            await Assert.That(Distance(original, higher)).IsLessThan(1e-13);
        }
    }

    [Test]
    public async Task Should_enclose_analytic_lengths_and_agree_with_native_subdivision()
    {
        var w = Math.Sqrt(.5);
        var polynomial = MakeCurve([new(default, 1), new(new(1, 1, 0), 1), new(new(2, 0, 0), 1)]);
        var rational = MakeCurve([new(new(1, 0, 0), 1), new(new(w, w, 0), w), new(new(0, 1, 0), 1)]);
        var native = (await LoftCircleMatchingTests.ReadNative())["bezier-lengths"];
        var index = 0;
        foreach (var (curve, exact) in new[] { (polynomial, Math.Sqrt(2) + Math.Asinh(1)), (rational, Math.PI / 2) })
        {
            await Assert.That(curve.TryGetLengthBounds(new(0, 1), 2e-5, out var bounds)).IsTrue();
            await Assert.That(exact).IsGreaterThanOrEqualTo(bounds.Lower);
            await Assert.That(exact).IsLessThanOrEqualTo(bounds.Upper);
            await Assert.That(native[index]).IsEqualTo(native[index + 1]);
            await Assert.That(native[index + 2]).IsLessThanOrEqualTo(1e-5);
            await Assert.That(Math.Abs(exact - native[index])).IsLessThan(native[index + 2] + 1e-13);
            index += 3;
        }
    }

    private static HomogeneousBSplineCurve MakeCurve(HomogeneousPoint3d[] controls)
    {
        var knots = new double[controls.Length * 2];
        knots.AsSpan(controls.Length).Fill(1);
        return new(controls.Length - 1, controls, knots);
    }

    private static HomogeneousBSplineSurface MakeStrip(bool alongU)
    {
        var controls = new HomogeneousPoint3d[12];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 4; j++)
                controls[alongU ? 4 * i + j : 3 * j + i] = new(new(i, j, (i + 2 * j) % 5), 1 + (i - j) / 4d);
        double[] axis = [2, 2, 2, 4, 4, 4];
        double[] transverse = [0, 0, .3, .7, 1, 1];
        return alongU ? new(2, 1, controls, axis, transverse) : new(1, 2, controls, transverse, axis);
    }

    private static HomogeneousPoint3d EvaluateCubic(double t)
    {
        var s = 1 - t;
        double[] weights = [s * s * s, 3 * s * s * t, 3 * s * t * t, t * t * t];
        var numerator = default(Vector3d);
        var denominator = 0d;
        for (var i = 0; i < weights.Length; i++)
        {
            numerator = numerator.Add(Cubic[i].Numerator.Scale(weights[i]));
            denominator += Cubic[i].Weight * weights[i];
        }
        return new(numerator, denominator);
    }

    private static async Task CheckNet(HomogeneousPoint3d[] controls, double[] native, int offset = 0, double tolerance = 1e-12)
    {
        await Assert.That(native.Length - offset).IsEqualTo(4 * controls.Length);
        foreach (var control in controls)
        {
            var expected = new HomogeneousPoint3d(new(native[offset], native[offset + 1], native[offset + 2]), native[offset + 3]);
            await Assert.That(Distance(control, expected)).IsLessThan(tolerance);
            offset += 4;
        }
    }

    private static double Distance(HomogeneousPoint3d a, HomogeneousPoint3d b)
    {
        var weight = a.Weight - b.Weight;
        return Math.Sqrt(a.Numerator.Subtract(b.Numerator).LengthSquared + weight * weight);
    }
}
