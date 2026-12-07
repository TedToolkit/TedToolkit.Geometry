namespace TedToolkit.Geometry.Tests;

internal sealed class ExtrusionRecognitionTests
{
    [Test]
    [Arguments(0, true)]
    [Arguments(1, true)]
    [Arguments(2, true)]
    [Arguments(3, false)]
    [Arguments(4, false)]
    [Arguments(5, false)]
    [Arguments(6, true)]
    [Arguments(7, false)]
    public async Task Should_match_native_recognition_and_recover_the_spline_chart(int scenario, bool expected)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-recognition-{scenario}"];
        var source = Fixture(scenario);
        var recognized = source.TryRecognizeLinearExtrusion(out var extrusion);
        await Assert.That(native[0] != 0).IsEqualTo(expected);
        await Assert.That(recognized).IsEqualTo(expected);
        if (extrusion is null)
            return;

        await Assert.That(extrusion.SwapsAxes).IsEqualTo(native[1] != 0);
        await Assert.That(extrusion.SwapsAxes).IsEqualTo(scenario == 2);
        await Assert.That(extrusion.Domain).IsEqualTo(new Bounds2d(native[5], native[6], native[7], native[8]));
        await Assert.That(extrusion.Surface.TranslationPerUnit).IsEqualTo(new Vector3d(native[2], native[3], native[4]));
        foreach (var uFraction in new[] { 0d, .11, .37, .5, .83, 1d })
        foreach (var vFraction in new[] { 0d, .19, .37, .5, .91, 1d })
        {
            var u = 2 + 3 * uFraction;
            var v = 3 + 4 * vFraction;
            var uv = extrusion.SwapsAxes ? new Point2d(v, u) : new(u, v);
            var mapped = extrusion.ToExtrusionParameters(uv);
            var back = extrusion.ToSplineParameters(mapped);
            await Assert.That(back.OffsetFrom(uv).Length).IsLessThan(3e-14);
            var recovered = extrusion.Surface.Evaluate(mapped.X, mapped.Y);
            await Assert.That(recovered.OffsetFrom(source.Evaluate(uv.X, uv.Y)).Length).IsLessThan(2e-13);
        }
        var fractions = new[] { 0d, .37, 1d };
        for (var i = 0; i < fractions.Length; i++)
        {
            var u = 2 + 3 * fractions[i];
            var v = 3 + 4 * fractions[i];
            var mapped = extrusion.ToExtrusionParameters(extrusion.SwapsAxes ? new(v, u) : new(u, v));
            var point = extrusion.Surface.Evaluate(mapped.X, mapped.Y);
            var start = 9 + i * 3;
            await Assert.That(point.OffsetFrom(new(native[start], native[start + 1], native[start + 2])).Length).IsLessThan(2e-13);
        }
        if (scenario == 6)
            await Assert.That(extrusion.ToExtrusionParameters(new(3.5, 5))).IsEqualTo(new Point2d(3.5, 6));
    }

    [Test]
    public async Task Should_control_near_extrusion_recognition_with_a_model_space_tolerance()
    {
        var source = Fixture(3);
        await Assert.That(source.TryRecognizeLinearExtrusion(out _, tolerance: .09)).IsFalse();
        var recognized = source.TryRecognizeLinearExtrusion(out var result, tolerance: .11);
        await Assert.That(recognized).IsTrue();
        var extrusion = result!;
        var position = new Point2d(3.5, 6);
        var error = extrusion.Surface.Evaluate(position.X, position.Y).OffsetFrom(source.Evaluate(position.X, position.Y)).Length;
        await Assert.That(error).IsGreaterThan(0).And.IsLessThan(.11);
        await Assert.That(() => source.TryRecognizeLinearExtrusion(out _, tolerance: double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => extrusion.ToExtrusionParameters(new(1, 6))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => extrusion.ToSplineParameters(new(3, 8))).Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineSurface Fixture(int scenario)
    {
        var degree = scenario == 5 ? 1 : 2;
        var controlCount = 2 * (degree + 1);
        var controls = new Point3d[controlCount];
        var rational = scenario is 1 or 4 or 6;
        var weights = rational ? new double[controlCount] : [];
        for (var i = 0; i <= degree; i++)
        {
            var point = new Point3d(i, i == 1 ? 1 : 0, 3);
            var translation = scenario == 7 ? default : new Vector3d(scenario == 3 && i == 1 ? 1.1 : 1, -2, 4);
            controls[2 * i] = point;
            controls[2 * i + 1] = point.Along(translation, 1);
            if (rational)
            {
                var weight = i == 1 ? 1.5 : 1;
                weights[2 * i] = weight;
                weights[2 * i + 1] = scenario == 6 ? 3 * weight : scenario == 4 && i == 1 ? .8 : weight;
            }
        }
        double[] knots = degree == 1 ? [2, 2, 5, 5] : [2, 2, 2, 5, 5, 5];
        var surface = new BSplineSurface(degree, 1, controls, knots, [3, 3, 7, 7], weights);
        return scenario == 2 ? surface.SwapUV() : surface;
    }
}
