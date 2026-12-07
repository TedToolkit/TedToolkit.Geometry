namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectiveCurveEditingTests
{
    private static readonly double[] Knots = [0, 0, 0, .4, 1, 1, 1];
    private static readonly double[] Sites = [0, .13, .4, .66, 1];

    [Test]
    public async Task Should_split_and_rebuild_pinned_coordinate_functions_with_signed_and_zero_weights()
    {
        var source = Mixed();
        var native = await LoftCircleMatchingTests.ReadNative();
        var (x, y, z, weight) = source.GetCoordinateFunctions();
        var numerator = native["projective-edit-numerator"];
        for (var i = 0; i < source.ControlPoints.Length; i++)
        {
            await Assert.That(x.Coefficients[i]).IsEqualTo(numerator[3 * i]);
            await Assert.That(y.Coefficients[i]).IsEqualTo(numerator[3 * i + 1]);
            await Assert.That(z.Coefficients[i]).IsEqualTo(numerator[3 * i + 2]);
        }
        await Assert.That(weight.Coefficients.SequenceEqual(native["projective-edit-weight"])).IsTrue();
        await Assert.That(source.GetWeightFunction().Coefficients.SequenceEqual(weight.Coefficients)).IsTrue();
        var recovered = HomogeneousBSplineCurve.FromCoordinateFunctions(x, y, z, weight);
        await CheckCurve(recovered, native["projective-edit-roundtrip"]);
        await CheckCurve(HomogeneousBSplineCurve.FromCoordinateFunctions(x, y, z), native["projective-edit-polynomial"]);
        foreach (var t in Sites)
        {
            var point = source.EvaluateHomogeneous(t);
            var assembled = new HomogeneousPoint3d(new(x.Evaluate(t), y.Evaluate(t), z.Evaluate(t)), weight.Evaluate(t));
            await Assert.That(Distance(point, assembled)).IsLessThan(1e-13);
        }
        var refined = source.InsertKnots([.7, .4, .2]);
        await CheckControls(refined.ControlPoints.ToArray(), native["projective-edit-refined"], 0);
        await Assert.That(refined.Knots.SequenceEqual(new double[] { 0, 0, 0, .2, .4, .4, .7, 1, 1, 1 })).IsTrue();
        var moved = new BSplineCurveFunction(2, [1, 2, 3, 4], [0, 0, 0, .41, 1, 1, 1]);
        await Assert.That(() => HomogeneousBSplineCurve.FromCoordinateFunctions(x, y, z, moved)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_match_the_pinned_fractional_parameter_map_and_derivative_chain()
    {
        var source = Positive();
        var native = await LoftCircleMatchingTests.ReadNative();
        var mapped = source.ReparameterizeProjective(2, .25, 1, 1);
        await CheckCurve(mapped, native["projective-edit-fractional"]);
        var samples = native["projective-edit-samples"];
        for (var i = 0; i < Sites.Length; i++)
        {
            var t = Sites[i];
            var s = (2 * t + .25) / (t + 1);
            var before = source.EvaluateWithDerivative(t);
            var after = mapped.EvaluateWithDerivative(s);
            var pinned = new Point3d(samples[3 * i], samples[3 * i + 1], samples[3 * i + 2]);
            await Assert.That(after.Point.OffsetFrom(pinned).Length).IsLessThan(1e-12);
            await Assert.That(after.Point.OffsetFrom(before.Point).Length).IsLessThan(1e-12);
            await Assert.That(before.Derivative.Subtract(after.Derivative.Scale(1.75 / ((1 + t) * (1 + t)))).Length).IsLessThan(1e-11);
        }
    }

    [Test]
    public async Task Should_match_the_pinned_prescribed_and_equal_endpoint_weights()
    {
        var source = Positive();
        var native = await LoftCircleMatchingTests.ReadNative();
        var authored = source.Reparameterize(new(-2, 3));
        var prescribed = authored.ReparameterizeEndpointWeights(2, 4);
        var equal = source.ReparameterizeEndpointWeights(1.25, 1.25).Reparameterize(new(2, 5));
        await CheckCurve(prescribed, native["projective-edit-end-weights"]);
        await CheckCurve(equal, native["projective-edit-equal-weights"]);
        await Assert.That(prescribed.ControlPoints[0].Weight).IsEqualTo(2);
        await Assert.That(prescribed.ControlPoints[^1].Weight).IsEqualTo(4);
        await Assert.That(equal.ControlPoints[0].Weight).IsEqualTo(1.25);
        await Assert.That(equal.ControlPoints[^1].Weight).IsEqualTo(1.25);
        foreach (var t in Sites)
        {
            var s = MapEndpointWeights(t, Math.Sqrt(1d / 2), Math.Sqrt(3d / 4));
            var q = MapEndpointWeights(t, Math.Sqrt(1d / 1.25), Math.Sqrt(3d / 1.25));
            var expected = source.Evaluate(t);
            await Assert.That(prescribed.Evaluate(-2 + 5 * s).OffsetFrom(expected).Length).IsLessThan(1e-12);
            await Assert.That(equal.Evaluate(2 + 3 * q).OffsetFrom(expected).Length).IsLessThan(1e-12);
        }

        static double MapEndpointWeights(double t, double first, double last) => last * t / (first * (1 - t) + last * t);
    }

    [Test]
    public async Task Should_scale_large_projective_maps_and_keep_signed_and_zero_controls()
    {
        var source = Mixed();
        var finite = source.ReparameterizeProjective(2, .25, 1, 1);
        var scaled = source.ReparameterizeProjective(-2e250, -.25e250, -1e250, -1e250);
        for (var i = 0; i < source.ControlPoints.Length; i++)
        {
            var sign = Math.Sign(source.ControlPoints[i].Weight);
            await Assert.That(Math.Sign(scaled.ControlPoints[i].Weight)).IsEqualTo(sign);
            await Assert.That(Math.Sign(finite.ControlPoints[i].Weight)).IsEqualTo(sign);
        }
        await Assert.That(scaled.ControlPoints[1].Numerator.Length).IsGreaterThan(0);
        foreach (var t in new[] { 0, .12, .81, 1 })
        {
            var s = (2 * t + .25) / (t + 1);
            var before = source.Evaluate(t);
            await Assert.That(finite.Evaluate(s).OffsetFrom(before).Length).IsLessThan(1e-11);
            await Assert.That(scaled.Evaluate(s).OffsetFrom(before).Length).IsLessThan(1e-11);
        }
        var changed = source.ReparameterizeEndpointWeights(2, 6);
        await Assert.That(changed.ControlPoints[1].Weight).IsEqualTo(0);
        await Assert.That(changed.ControlPoints[2].Weight).IsLessThan(0);
    }

    [Test]
    public async Task Should_refuse_singular_nonincreasing_and_pole_crossing_maps()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        await Assert.That(native["projective-edit-refusals"].All(value => value == 1)).IsTrue();
        var source = Positive();
        await Assert.That(() => source.ReparameterizeProjective(0, 1, 1, 0)).Throws<ArgumentException>();
        await Assert.That(() => source.ReparameterizeProjective(1, 1, 1, 1)).Throws<ArgumentException>();
        await Assert.That(() => source.ReparameterizeProjective(-1, 0, 1, -.4)).Throws<ArgumentException>();
        await Assert.That(() => source.ReparameterizeProjective(-1, 0, 1, -.47)).Throws<ArgumentException>();
        await Assert.That(() => source.ReparameterizeEndpointWeights(0, 3)).Throws<ArgumentException>();
        await Assert.That(() => source.ReparameterizeEndpointWeights(-1, 3)).Throws<ArgumentException>();
    }

    private static HomogeneousBSplineCurve Positive() => new(2,
        [new(default, 1), new(new(.5, 1, -.25), .5), new(new(4, -2, 0), 2), new(new(12, 3, 6), 3)], Knots);

    private static HomogeneousBSplineCurve Mixed() => new(2,
        [new(new(1, -2, 3), 1), new(new(4, 2, 0), 0), new(new(2, 6, 1), -.5), new(new(0, 1, 2), 2)], Knots);

    private static async Task CheckCurve(HomogeneousBSplineCurve curve, double[] row)
    {
        for (var i = 0; i < curve.Knots.Length; i++)
            await Assert.That(curve.Knots[i]).IsEqualTo(row[i]).Within(1e-14);
        await CheckControls(curve.ControlPoints.ToArray(), row, curve.Knots.Length);
    }

    private static async Task CheckControls(HomogeneousPoint3d[] controls, double[] row, int offset)
    {
        await Assert.That(row.Length - offset).IsEqualTo(4 * controls.Length);
        foreach (var point in controls)
        {
            var expected = new HomogeneousPoint3d(new(row[offset], row[offset + 1], row[offset + 2]), row[offset + 3]);
            await Assert.That(Distance(point, expected)).IsLessThan(1e-12);
            offset += 4;
        }
    }

    private static double Distance(HomogeneousPoint3d a, HomogeneousPoint3d b) =>
        double.Hypot(a.Numerator.Subtract(b.Numerator).Length, a.Weight - b.Weight);
}
