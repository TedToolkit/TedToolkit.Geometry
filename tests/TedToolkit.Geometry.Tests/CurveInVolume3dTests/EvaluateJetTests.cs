namespace TedToolkit.Geometry.Tests;

internal sealed class CurveInVolumeEvaluationTests
{
    /// <summary>Compares the lifted curve jet for both input spaces and the source endpoint.</summary>
    [Test]
    [Arguments("parameters", VolumeInputSpace.Parameters, .35)]
    [Arguments("model", VolumeInputSpace.Model, .75)]
    [Arguments("end", VolumeInputSpace.Model, 1d)]
    public async Task Should_lift_the_source_curve_jet(string scenario, VolumeInputSpace inputSpace, double parameter)
    {
        var source = new HermiteCurve3d(new(1.5, .25, .3), new(1.25, -.2, .9), new(2.6, 1.1, 1.2), new(.5, 1.3, .2));
        var curve = new CurveInVolume3d(source, VolumeCompositionFixture.Create(), inputSpace);
        var native = (await CurvatureSampleReference.Read())[$"volume-curve-{scenario}"];
        var (point, first, second, third) = curve.EvaluateJet(parameter, SplineKnotSide.Right);
        await VolumeCompositionFixture.Compare(point, native);
        await VolumeCompositionFixture.Compare(first.AsPoint(), native, 3);
        await VolumeCompositionFixture.Compare(second.AsPoint(), native, 6);
        await Assert.That(third.HasValue).IsTrue();
        await VolumeCompositionFixture.Compare(third!.Value.AsPoint(), native, 9);
        await Assert.That(curve.Evaluate(parameter).OffsetFrom(point).Length).IsLessThan(2e-13);
        await Assert.That(curve.DomainStart).IsEqualTo(source.DomainStart);
        await Assert.That(curve.DomainEnd).IsEqualTo(source.DomainEnd);
    }

    /// <summary>Passes the requested knot side through a positional break in the source curve.</summary>
    [Test]
    public async Task Should_retain_the_two_sides_of_a_source_break()
    {
        var source = BSplineCurve.FromControlNet(1, [new(1, 0, 0), new(1, 0, 1), new(2, 1, 1), new(3, 1, 2)],
            [0, 0, 1, 1, 2, 2]);
        var map = new TwistVolume(Frame3d.Identity, 4);
        var curve = new CurveInVolume3d(source, map);
        var first = curve.EvaluateJet(1, SplineKnotSide.Left);
        var second = curve.EvaluateJet(1, SplineKnotSide.Right);
        await Assert.That(first.Position).IsEqualTo(map.Evaluate(new(1, 0, 1)));
        await Assert.That(second.Position).IsEqualTo(map.Evaluate(new(2, 1, 1)));
        await Assert.That(first.FirstDerivative).IsNotEqualTo(second.FirstDerivative);
    }
}
