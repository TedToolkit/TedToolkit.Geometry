namespace TedToolkit.Geometry.Tests;

internal sealed class CurveInVolumeExactSplineTests
{
    /// <summary>Compares extracted rational splines in their original parameterization with the native mapped curves.</summary>
    [Test]
    [Arguments("affine")]
    [Arguments("twist")]
    [Arguments("tilted")]
    [Arguments("bend")]
    [Arguments("unbend")]
    [Arguments("chain")]
    public async Task Should_extract_curve_splines_without_reparameterization(string name)
    {
        var map = ExactVolumeSplineFixture.Map(name);
        var source = new BSplineCurve(2, [ExactVolumeSplineFixture.CurveControl(name, 0),
            ExactVolumeSplineFixture.CurveControl(name, 1), ExactVolumeSplineFixture.CurveControl(name, 2)],
            [0, 0, 0, 1, 1, 1], [1, 1.4, 1.8]);
        var curve = new CurveInVolume3d(source, map.Volume, map.Space);
        var native = (await CurvatureSampleReference.Read())[$"exact-volume-curve-{name}"];
        await Assert.That(native[0]).IsEqualTo(name == "affine" ? 0d : 1d);
        await Assert.That(curve.TryGetExactSpline(out var spline)).IsTrue();
        var extracted = (BSplineCurve)spline!;
        await Assert.That(extracted.Knots.SequenceEqual(source.Knots)).IsTrue();
        await Assert.That(extracted.Weights.SequenceEqual(source.Weights)).IsTrue();
        double[] parameters = [.13, .59, .91];
        for (var i = 0; i < parameters.Length; i++)
        {
            var (point, first, second, _) = extracted.EvaluateJet(parameters[i], SplineKnotSide.Right);
            await VolumeCompositionFixture.Compare(point, native, 1 + 9 * i);
            await VolumeCompositionFixture.Compare(first.AsPoint(), native, 4 + 9 * i);
            await VolumeCompositionFixture.Compare(second.AsPoint(), native, 7 + 9 * i);
        }
    }

    /// <summary>Rejects a nonconstant height that lies inside the pinned implementation's sampling tolerance.</summary>
    [Test]
    public async Task Should_refuse_a_small_nonaffine_twist()
    {
        var map = ExactVolumeSplineFixture.Map("nonlinear");
        var source = new BSplineCurve(2, [ExactVolumeSplineFixture.CurveControl("nonlinear", 0),
            ExactVolumeSplineFixture.CurveControl("nonlinear", 1), ExactVolumeSplineFixture.CurveControl("nonlinear", 2)],
            [0, 0, 0, 1, 1, 1], [1, 1.4, 1.8]);
        var curve = new CurveInVolume3d(source, map.Volume, map.Space);
        var native = (await CurvatureSampleReference.Read())["exact-volume-curve-nonlinear"];
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(curve.TryGetExactSpline(out _)).IsFalse();
        await VolumeCompositionFixture.Compare(curve.Evaluate(.59), native, 10);
    }

    /// <summary>Preserves homogeneous controls at infinity when the entire volume is affine.</summary>
    [Test]
    public async Task Should_preserve_zero_weight_controls_through_an_affine_volume()
    {
        var controls = new HomogeneousPoint3d[] { new(new(1, 0, 0), 1), new(new(0, 1, 0), 0), new(new(3, 1, 0), 1) };
        var source = new HomogeneousBSplineCurve(2, controls, [0, 0, 0, 1, 1, 1]);
        var volume = ExactVolumeSplineFixture.Map("affine").Volume;
        var curve = new CurveInVolume3d(source, volume);
        await Assert.That(curve.TryGetExactSpline(out var spline)).IsTrue();
        var extracted = (HomogeneousBSplineCurve)spline!;
        await Assert.That(extracted.ControlPoints[1].Weight).IsEqualTo(0d);
        await Assert.That(extracted.Evaluate(.35).OffsetFrom(curve.Evaluate(.35)).Length).IsLessThan(2e-13);
    }
}
