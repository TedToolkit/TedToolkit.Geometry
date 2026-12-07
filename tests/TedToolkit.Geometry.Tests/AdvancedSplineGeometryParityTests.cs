namespace TedToolkit.Geometry.Tests;

internal sealed class AdvancedSplineGeometryParityTests
{
    private static readonly double[] QuadraticKnots = [0, 0, 0, 1, 1, 1];
    private static readonly double[] LinearKnots = [0, 0, 1, 1];

    [Test]
    public async Task Should_match_lifted_derivatives_on_each_side_of_a_knot_and_at_a_projection_pole()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var curve = Corner().ToHomogeneousCurve();
        foreach (var (label, side) in new[] { ("left", SplineKnotSide.Left), ("right", SplineKnotSide.Right) })
        {
            var derivatives = new HomogeneousPoint3d[4];
            var point = curve.EvaluateHomogeneousDerivatives(.5, derivatives, side);
            var reference = native[$"advanced-homogeneous-{label}"];
            await CheckHomogeneous(point, reference, 0);
            for (var i = 0; i < derivatives.Length; i++)
                await CheckHomogeneous(derivatives[i], reference, 4 * (i + 1));
        }

        var zero = new HomogeneousBSplineCurve(1, [new(new(2, 1, 0), 1), new(new(0, 1, 0), -1)], LinearKnots);
        var result = zero.EvaluateHomogeneousDerivatives(.5, []);
        await CheckHomogeneous(result, native["advanced-homogeneous-zero"], 0);
        await Assert.That(zero.TryEvaluate(.5, out _)).IsFalse();
    }

    [Test]
    public async Task Should_match_equal_chord_sampling_and_sampled_acceleration()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var arc = Quarter();
        var (samples, error) = arc.SampleByChordLength(8, 1e-6);
        await Assert.That(samples.Length).IsEqualTo(9);
        await Assert.That(error).IsLessThanOrEqualTo(1e-6);
        var reference = native["advanced-equal-chords"];
        for (var i = 0; i < samples.Length; i++)
        {
            await Assert.That(samples[i].Parameter).IsEqualTo(reference[4 * i]).Within(1e-6);
            await Assert.That(samples[i].Point.OffsetFrom(ReadPoint(reference, 4 * i + 1)).Length).IsLessThan(2e-6);
        }

        var parabola = Parabola();
        var values = native["advanced-acceleration"];
        await Assert.That(arc.SampleMaximumSecondDerivative()).IsEqualTo(values[0]).Within(1e-10);
        await Assert.That(Corner().SampleMaximumSecondDerivative()).IsEqualTo(values[1]).Within(1e-10);
        await Assert.That(parabola.SampleMaximumSecondDerivative()).IsEqualTo(values[2]).Within(1e-12);
        await Assert.That(() => arc.SampleByChordLength(1)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_match_planar_offset_derivatives_and_keep_orientation_at_an_inflection()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        foreach (var (key, curve, t, distance) in new[] { ("arc", Quarter(), .37, .5), ("parabola", Parabola(), .3, -.2) })
        {
            await Assert.That(curve.TryEvaluatePlanarOffsetDerivatives(t, distance, new(0, 0, 1), out var first, out var second)).IsTrue();
            var expected = native[$"advanced-offset-{key}"];
            await Assert.That(first.Subtract(ReadVector(expected, 0)).Length).IsLessThan(1e-11);
            await Assert.That(second.Subtract(ReadVector(expected, 3)).Length).IsLessThan(1e-11);
        }

        var inflection = new BSplineCurve(3, [new(0, -.125, 0), new(1d / 3, .125, 0), new(2d / 3, -.125, 0), new(1, .125, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        await Assert.That(inflection.TryEvaluatePlanarOffsetDerivatives(.5, .2, new(0, 0, 3), out var tangent, out var bend)).IsTrue();
        await Assert.That(tangent.Subtract(new(1, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(bend.Subtract(new(-1.2, 0, 0)).Length).IsLessThan(1e-12);
        var constant = new BSplineCurve(1, [default, default], LinearKnots);
        await Assert.That(constant.TryEvaluatePlanarOffsetDerivatives(.5, 1, new(0, 0, 1), out _, out _)).IsFalse();
    }

    [Test]
    [Arguments("tangent", CurveExtensionMode.Tangent)]
    [Arguments("reflection", CurveExtensionMode.Reflection)]
    [Arguments("natural", CurveExtensionMode.MaximumContinuity)]
    public async Task Should_keep_the_old_curve_domain_under_both_extension_types(string key, CurveExtensionMode mode)
    {
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"advanced-curve-{key}"];
        var source = new BSplineCurve(3, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);
        var lengthened = source.ExtendByRelativeDistance(.5, CurveEnd.End, mode);
        var retimed = source.ExtendToParameter(-.4, mode);
        await Assert.That(lengthened.Evaluate(lengthened.DomainEnd).X).IsEqualTo(expected[0]).Within(1e-7);
        await Assert.That(lengthened.Evaluate(.4).X).IsEqualTo(expected[1]).Within(1e-10);
        await Assert.That(retimed.DomainStart).IsEqualTo(expected[2]).Within(1e-12);
        await Assert.That(retimed.Evaluate(.4).X).IsEqualTo(expected[3]).Within(1e-10);
    }

    internal static BSplineCurve Quarter() => new(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], QuadraticKnots, [1, Math.Sqrt(.5), 1]);

    private static BSplineCurve Corner() => new(2, [default, new(.5, 1, 0), new(1, 0, 0), new(2, -1, 0), new(3, 2, 0)],
        [0, 0, 0, .5, .5, 1, 1, 1], [1, 2, 1, 2, 1]);

    private static BSplineCurve Parabola() => new(2, [default, new(.5, 0, 0), new(1, 1, 0)], QuadraticKnots);

    internal static Point3d ReadPoint(double[] values, int offset) => new(values[offset], values[offset + 1], values[offset + 2]);

    internal static Vector3d ReadVector(double[] values, int offset) => new(values[offset], values[offset + 1], values[offset + 2]);

    private static async Task CheckHomogeneous(HomogeneousPoint3d point, double[] values, int offset)
    {
        await Assert.That(point.Numerator.Subtract(ReadVector(values, offset)).Length).IsLessThan(1e-11);
        await Assert.That(point.Weight).IsEqualTo(values[offset + 3]).Within(1e-11);
    }
}
