using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class ApproximateSpiralTests
{
    [Test]
    [Arguments("adaptive", 2d, 2d, 5d, true, 0, 1e-3)]
    [Arguments("fixed-right", 2d, 2d, 5d, true, 9, 1e-3)]
    [Arguments("fixed-left", 2d, 2d, 5d, false, 9, 1e-3)]
    [Arguments("two-sites", 2d, 4d, 1e-4, true, 2, 1e-3)]
    [Arguments("apex", -5e-8, 3d, 1.5d, true, 0, 5e-5)]
    [Arguments("limit", 2d, 2d, 124d, true, 0, 1e-9)]
    public async Task Should_match_native_sites_radial_deviation_and_endpoint_derivatives(string scenario, double startRadius,
        double endRadius, double turns, bool rightHanded, int points, double tolerance)
    {
        const double height = 10;
        var result = CurveOperations.ApproximateSpiral(height, startRadius, endRadius, turns, rightHanded,
            points == 0 ? null : points, tolerance);
        var curve = (BSplineCurve)CurveConverter.ToKernel(result.Curve);
        var rows = await LoftCircleMatchingTests.ReadNative();
        var native = rows["spiral-" + scenario];
        await Assert.That(curve.Degree).IsEqualTo((int)native[0]);
        await Assert.That(curve.ControlPoints.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.InterpolationPointCount).IsEqualTo(curve.ControlPoints.Length - 2);
        await Assert.That(result.ReachedRefinementLimit).IsEqualTo(scenario == "limit");
        if (scenario == "limit")
        {
            await Assert.That(result.InterpolationPointCount).IsEqualTo(995);
            await Assert.That(native[2]).IsGreaterThan(result.InterpolationPointCount);
        }
        else
            await Assert.That(result.InterpolationPointCount).IsEqualTo((int)native[2]);
        await Assert.That(result.MaximumMidpointRadialDeviation).IsEqualTo(native[3]).Within(1e-9);

        var index = 4;
        foreach (var t in new[] { 0d, .067, .193, .4, .53, .823, 1 })
        {
            var point = curve.Evaluate(t);
            await Assert.That(point.OffsetFrom(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThan(1e-8);
            await Assert.That(point.Z).IsEqualTo(height * t).Within(1e-9);
            index += 3;
        }
        foreach (var t in new[] { 0d, 1 })
        {
            var derivative = curve.EvaluateJet(t, t == 0 ? SplineKnotSide.Right : SplineKnotSide.Left).FirstDerivative;
            await Assert.That(derivative.Subtract(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThan(1e-7);
            index += 3;
        }

        var spans = result.InterpolationPointCount - 1;
        var middle = spans / 2d;
        var tSite = Math.Floor(middle) / spans;
        var radius = double.Lerp(Math.Max(0, startRadius), endRadius, tSite);
        var angle = (rightHanded ? Math.Tau : -Math.Tau) * turns * tSite;
        var expectedSite = new Point3d(radius * Math.Cos(angle), radius * Math.Sin(angle), height * tSite);
        await Assert.That(curve.Evaluate(tSite).OffsetFrom(expectedSite).Length).IsLessThan(1e-8);
        if (scenario == "fixed-left")
            await Assert.That(native[8]).IsEqualTo(-rows["spiral-fixed-right"][8]).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_the_existing_world_helix_placement_and_validation()
    {
        var status = BSplineCurve.FitHelix(new(5, -7, 2), 10, 2, 3, 2.5, false, .002, out var curve);
        await Assert.That(status).IsEqualTo(HelixFitStatus.Success);
        var native = (await LoftCircleMatchingTests.ReadNative())["spiral-world-helix"];
        var index = 0;
        foreach (var t in new[] { 0d, .193, .4, .823, 1 })
        {
            var jet = curve!.EvaluateJet(t, t == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            await Assert.That(jet.Position.OffsetFrom(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThan(1e-8);
            await Assert.That(jet.FirstDerivative.Subtract(new(native[index + 3], native[index + 4], native[index + 5])).Length).IsLessThan(1e-8);
            index += 6;
        }
    }

    [Test]
    public async Task Should_refuse_invalid_dimensions_and_an_empty_adaptive_seed()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["spiral-refusals"];
        await Assert.That(native).IsEquivalentTo(new[] { 1d, 1d, 1d, 1d, 1d });
        await Assert.That(() => BSplineCurve.ApproximateSpiral(0, 2, 2, 5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineCurve.ApproximateSpiral(10, -1, 2, 5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineCurve.ApproximateSpiral(10, 0, 5e-8, 5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineCurve.ApproximateSpiral(10, 2, 2, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineCurve.ApproximateSpiral(10, 2, 2, 1e-4)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineCurve.ApproximateSpiral(10, 2, 2, 5, interpolationPointCount: 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineCurve.ApproximateSpiral(10, 2, 2, 5, interpolationPointCount: int.MaxValue))
            .Throws<ArgumentOutOfRangeException>();
    }
}
