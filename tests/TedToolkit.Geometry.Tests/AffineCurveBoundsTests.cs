namespace TedToolkit.Geometry.Tests;

internal sealed class AffineCurveBoundsTests
{
    private static readonly PlaneProjection3d Projection = PlaneProjection3d.Parallel(new(0, 0, 4), new(0, 0, 1));

    [Test]
    [Arguments("left-limit")]
    [Arguments("right-knot")]
    [Arguments("end-knot")]
    [Arguments("unequal-interior")]
    [Arguments("outside")]
    [Arguments("equal-weight")]
    [Arguments("line")]
    [Arguments("reversed-line")]
    public async Task Should_bound_the_native_affine_projected_distance(string name)
    {
        var native = await Native();
        var (curve, parameter, target) = ReadPointCase(name);
        var row = native[name];
        var success = Projection.TryGetAffineDistanceBounds(curve, parameter, target, out var interval);
        await Assert.That(success).IsEqualTo(row[0] == 1);
        if (!success)
        {
            await Assert.That(interval).IsEqualTo(ParameterInterval.Empty);
            return;
        }
        var evaluated = curve.Evaluate(parameter);
        var expectedDistance = double.Hypot(evaluated.X - target.X, evaluated.Y - target.Y);
        await Assert.That(interval.Min <= expectedDistance && expectedDistance <= interval.Max).IsTrue();
        var slack = 1e-12 * Math.Max(1, expectedDistance);
        await Assert.That(interval.Min).IsEqualTo(row[1]).Within(slack);
        await Assert.That(interval.Max).IsEqualTo(row[2]).Within(slack);
        await Assert.That(interval.Length).IsLessThan(slack);
    }

    [Test]
    [Arguments("segment-jet")]
    [Arguments("line-jet")]
    [Arguments("reversed-jet")]
    public async Task Should_enclose_native_line_positions_and_derivatives_across_a_parameter_span(string name)
    {
        var native = await Native();
        ICurve3d curve = name switch
        {
            "segment-jet" => new LineSegment3d(new(1, 2, 3), new(5, 4, 3)),
            "line-jet" => ReadPointCase("line").Curve,
            _ => ReadPointCase("reversed-line").Curve,
        };
        var range = new ParameterInterval(.25, .75);
        await Assert.That(AffineCurveBounds.TryGetJet(curve, range, out var position, out var derivative)).IsTrue();
        RoundedInterval[] actual = [position.X, position.Y, position.Z, derivative.X, derivative.Y, derivative.Z];
        var row = native[name];
        for (var i = 0; i < actual.Length; i++)
        {
            await Assert.That(actual[i].Low).IsEqualTo(row[2 * i]).Within(3e-12);
            await Assert.That(actual[i].High).IsEqualTo(row[2 * i + 1]).Within(3e-12);
        }
        foreach (var parameter in new[] { .25, .5, .75 })
        {
            var sample = curve.EvaluateJet(parameter, SplineKnotSide.Right);
            double[] values = [sample.Position.X, sample.Position.Y, sample.Position.Z,
                sample.FirstDerivative.X, sample.FirstDerivative.Y, sample.FirstDerivative.Z];
            for (var i = 0; i < values.Length; i++)
                await Assert.That(actual[i].Low <= values[i] && values[i] <= actual[i].High).IsTrue();
        }
    }

    [Test]
    public async Task Should_prove_exact_projection_zero_without_rounding_the_product_sum()
    {
        var native = (await Native())["signed-products"].Chunk(2).ToArray();
        double[] scales = [Math.ScaleB(1, 1000), Math.ScaleB(1, -480), .1, 1, double.MaxValue, Math.ScaleB(1, -1023)];
        for (var i = 0; i < scales.Length; i++)
        {
            var x = scales[i];
            await Assert.That(AffineCurveBounds.AreSignedProductsZero([(x, 2, false), (x, 3, false), (x, 4, true), (x, 1, true)]))
                .IsEqualTo(native[i][0] == 1);
            await Assert.That(AffineCurveBounds.AreSignedProductsZero([(x, 2, false), (x, 3, false), (x, 4, true), (x, 0, true)]))
                .IsEqualTo(native[i][1] == 1);
        }
        var segment = new LineSegment3d(new(1e16, 3, 10), new(1e16, 7, 11));
        await Assert.That(Projection.TryGetAffineDistanceBounds(segment, 0, new(1e16, 3, -20), out var zero)).IsTrue();
        await Assert.That(zero).IsEqualTo(new ParameterInterval(0));
        var perspective = PlaneProjection3d.Perspective(default, new(0, 0, 1), new(0, 0, 40));
        await Assert.That(perspective.TryGetAffineDistanceBounds(segment, 0, default, out _)).IsFalse();
        await Assert.That(Projection.TryGetAffineDistanceBounds(segment, double.NaN, default, out _)).IsFalse();
    }

    [Test]
    public async Task Should_keep_one_spline_span_for_jet_bounds()
    {
        var points = new BSplineCurve(1, [new(1, 2, 3), new(5, 4, 3), new(5, 9, 3)], [0, 0, 1, 2, 2], [2, 2, 2]);
        await Assert.That(AffineCurveBounds.TryGetJet(points, new(.25, .75), out var position, out var tangent)).IsTrue();
        await Assert.That(position.X.Low <= 2 && position.X.High >= 4).IsTrue();
        await Assert.That(tangent.X.Low <= 4 && tangent.X.High >= 4).IsTrue();
        await Assert.That(AffineCurveBounds.TryGetJet(points, new(.25, 1.25), out _, out _)).IsFalse();
        await Assert.That(AffineCurveBounds.TryGetJet(Jump(), new(1.25, 1.75), out _, out _)).IsFalse();
    }

    private static (ICurve3d Curve, double Parameter, Point3d Target) ReadPointCase(string name) => name switch
    {
        "left-limit" => (Jump(), Math.BitDecrement(1), default),
        "right-knot" => (Jump(), 1, default),
        "end-knot" => (Jump(), 2, default),
        "unequal-interior" => (Jump(), 1.5, default),
        "outside" => (Jump(), 3, default),
        "equal-weight" => (new HomogeneousBSplineCurve(1, [new(new(2, 4, 6), 2), new(new(10, 8, 6), 2)], [0, 0, 1, 1]),
            .25, new(0, .5, 100)),
        "line" => (new Line3d(new(1, 2, 3), new(2, 0, 0)), .5, default),
        "reversed-line" => (new Line3d(new(1, 2, 3), new(-2, 0, 0)), .5, default),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static HomogeneousBSplineCurve Jump() => new(1,
        [new(new(100, 0, 0), 1), new(new(1, 0, 0), 1), new(new(20, 0, 0), 2), new(new(10, 1, 0), 1)],
        [0, 0, 1, 1, 2, 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("affine_curve_bounds", "TEDTOOLKIT_AFFINE_CURVE_BOUNDS_REFERENCE");
}
