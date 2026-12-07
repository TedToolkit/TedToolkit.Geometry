namespace TedToolkit.Geometry.Tests;

internal sealed class SampledSplineOffsetParityTests
{
    private static readonly Vector3d Axis = new(0, 0, 1);

    [Test]
    public async Task Should_match_exact_line_offset()
    {
        var curve = new BSplineCurve(1, [default, new(2, 0, 0)], [0, 0, 1, 1]);
        var result = curve.ApproximatePlanarOffset(Axis.Scale(3), .5, 1e-4);
        var expected = (await LoftCircleMatchingTests.ReadNative())["offset-line"];
        await CheckAnalyticEndpoints(result, expected);
        await Assert.That(result.Evaluate(.5)).IsEqualTo(new Point3d(1, .5, 0));
    }

    [Test]
    [Arguments("quadratic", 3, .3)]
    [Arguments("quartic", 4, -.3)]
    [Arguments("quintic", 5, .3)]
    public async Task Should_match_the_pinned_analytic_circle_branch_and_requested_representation(string key, int degree, double distance)
    {
        var curve = AdvancedSplineGeometryParityTests.Quarter();
        var result = curve.ApproximatePlanarOffset(Axis, distance, 1e-4, degree);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"offset-arc-{key}"];
        await CheckAnalyticEndpoints(result, expected);
        for (var i = 0; i <= 8; i++)
        {
            var point = result.Evaluate(double.Lerp(result.DomainStart, result.DomainEnd, i / 8d));
            await Assert.That(point.OffsetFrom(default).Length).IsEqualTo(1 + distance).Within(1e-10);
        }
    }

    [Test]
    [Arguments("inherited", null, false, 3)]
    [Arguments("inherited-tangent", null, true, 2)]
    [Arguments("chord", SplineInterpolationParameterization.ChordLength, true, 3)]
    [Arguments("uniform", SplineInterpolationParameterization.Uniform, false, 3)]
    [Arguments("centripetal", SplineInterpolationParameterization.Centripetal, false, 3)]
    public async Task Should_match_planar_freeform_offsets_and_keep_the_nonunit_domain(string key,
        SplineInterpolationParameterization? parameterization, bool constrainTangents, int degree)
    {
        const double tolerance = 1e-4;
        var source = Freeform();
        var result = source.ApproximatePlanarOffset(Axis, .1, tolerance, degree, parameterization, constrainTangents);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"offset-free-{key}"];
        await Assert.That(result.Degree).IsEqualTo(degree);
        await Assert.That(result.DomainStart).IsEqualTo(expected[0]);
        await Assert.That(result.DomainEnd).IsEqualTo(expected[1]);
        var sites = new[] { -2d, -1.1, .5, 1.85, 3d };
        for (var i = 0; i < sites.Length; i++)
            await Assert.That(result.Evaluate(sites[i]).OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 2 + 3 * i)).Length)
                .IsLessThan(2 * tolerance);

        if (parameterization is null)
        {
            for (var i = 0; i <= 32; i++)
            {
                var t = double.Lerp(source.DomainStart, source.DomainEnd, i / 32d);
                var (point, derivative) = source.EvaluateWithDerivative(t);
                var displaced = point.Along(Axis.Cross(derivative).Divide(derivative.Length), .1);
                await Assert.That(result.Evaluate(t).OffsetFrom(displaced).Length).IsLessThan(2 * tolerance);
            }
        }
        if (constrainTangents)
        {
            var first = result.EvaluateWithDerivative(result.DomainStart).Derivative;
            var last = result.EvaluateWithDerivative(result.DomainEnd).Derivative;
            await Assert.That(first.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 17)).Length).IsLessThan(.015);
            await Assert.That(last.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 20)).Length).IsLessThan(.015);
            if (parameterization is null)
            {
                await Assert.That(first.Subtract(source.EvaluateWithDerivative(source.DomainStart).Derivative).Length).IsLessThan(1e-10);
                await Assert.That(last.Subtract(source.EvaluateWithDerivative(source.DomainEnd).Derivative).Length).IsLessThan(1e-10);
            }
        }
    }

    [Test]
    public async Task Should_refuse_invalid_tolerances_and_excessive_sample_counts_and_honor_cancellation()
    {
        var source = Freeform();
        var native = (await LoftCircleMatchingTests.ReadNative())["offset-curve-refusals"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        await Assert.That(() => source.ApproximatePlanarOffset(default, .1, 1e-4)).Throws<ArgumentException>();
        await Assert.That(() => source.ApproximatePlanarOffset(Axis, .1, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.ApproximatePlanarOffset(Axis, .1, 1e-20)).Throws<ArithmeticException>();
        await Assert.That(() => source.ApproximatePlanarOffset(Axis, .1, 1e-4, cancellationToken: new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("plane", false, SurfaceOffsetParameterization.Inherited, .5)]
    [Arguments("plane-refit", false, SurfaceOffsetParameterization.ChordLength, .5)]
    [Arguments("free", true, SurfaceOffsetParameterization.Inherited, .25)]
    public async Task Should_match_existing_exact_and_freeform_surface_offset_routes(string key, bool curved,
        SurfaceOffsetParameterization parameterization, double distance)
    {
        var knots = new double[] { 0, 0, 0, 0, 1, 1, 1, 1 };
        var points = new Point3d[16];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                points[4 * i + j] = new(i, j, curved ? .2 * i * i - .1 * j * j + .05 * i * j : 0);
        var source = new BSplineSurface(3, 3, points, knots, knots);
        var offset = source.ApproximateOffset(distance, 1e-4, parameterization);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"offset-surface-{key}"];
        await Assert.That(offset.DegreeU).IsEqualTo((int)expected[0]);
        await Assert.That(offset.DegreeV).IsEqualTo((int)expected[1]);
        var sites = new (double U, double V)[] { (0, 0), (.27, .18), (.55, .6), (.85, .31), (1, 1) };
        for (var i = 0; i < sites.Length; i++)
        {
            var (u, v) = sites[i];
            var sampled = offset.Evaluate(u, v);
            await Assert.That(sampled.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 2 + 3 * i)).Length)
                .IsLessThan(curved ? 2e-4 : 1e-12);
            await Assert.That(source.TryEvaluateNormal(u, v, out var normal)).IsTrue();
            await Assert.That(sampled.OffsetFrom(source.Evaluate(u, v).Along(normal, distance)).Length)
                .IsLessThan(curved ? 2e-4 : 1e-12);
        }
    }

    private static BSplineCurve Freeform() => new(3, [default, new(1, 2, 0), new(3, -1, 0), new(4, 1, 0), new(6, .5, 0)],
        [-2, -2, -2, -2, .5, 3, 3, 3, 3]);

    private static async Task CheckAnalyticEndpoints(BSplineCurve result, double[] native)
    {
        await Assert.That(result.Degree).IsEqualTo((int)native[0]);
        await Assert.That(result.Evaluate(result.DomainStart).OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(native, 1)).Length)
            .IsLessThan(1e-10);
        await Assert.That(result.Evaluate(result.DomainEnd).OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(native, 4)).Length)
            .IsLessThan(1e-10);
    }
}
