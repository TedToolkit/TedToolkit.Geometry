namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceNormalJetParityTests
{
    private static readonly double[] UnitKnots = [0, 0, 1, 1];

    [Test]
    [Arguments("plane", .3, SplineKnotSide.Left)]
    [Arguments("saddle", .3, SplineKnotSide.Left)]
    [Arguments("cylinder", .3, SplineKnotSide.Left)]
    [Arguments("fold-left", .5, SplineKnotSide.Left)]
    [Arguments("fold-right", .5, SplineKnotSide.Right)]
    public async Task Should_match_pinned_normal_partials_and_unit_normal_identities(string key, double u, SplineKnotSide sideU)
    {
        var chart = key switch
        {
            "plane" => Bilinear(0, 1),
            "saddle" => Bilinear(1, 1),
            "cylinder" => Cylinder(),
            _ => new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 1), new(2, 0, 0), new(2, 1, .25)],
                [0, 0, .5, 1, 1], UnitKnots),
        };
        var native = (await LoftCircleMatchingTests.ReadNative())[$"normal-jet-{key}"];
        await Assert.That(chart.TryEvaluateNormalDerivatives(u, .6, out var jet, sideU, SplineKnotSide.Left)).IsTrue();
        var actual = new[] { jet.DerivativeU, jet.DerivativeV, jet.DerivativeUU, jet.DerivativeUV, jet.DerivativeVV };
        for (var i = 0; i < actual.Length; i++)
        {
            var expected = new Vector3d(native[3 * i], native[3 * i + 1], native[3 * i + 2]);
            await Assert.That(actual[i].Subtract(expected).Length).IsLessThan(1e-10);
        }

        await Assert.That(jet.Normal.Length).IsEqualTo(1d).Within(1e-13);
        await Assert.That(jet.Normal.Dot(jet.DerivativeU)).IsEqualTo(0d).Within(1e-12);
        await Assert.That(jet.Normal.Dot(jet.DerivativeV)).IsEqualTo(0d).Within(1e-12);
        await Assert.That(jet.Normal.Dot(jet.DerivativeUV) + jet.DerivativeU.Dot(jet.DerivativeV)).IsEqualTo(0d).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_rank_deficiency_and_keep_the_normal_jet_when_model_units_scale()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["normal-jet-singular"];
        var singular = new BSplineSurface(1, 1, [default, new(0, 1, 0), default, new(0, 1, 0)], UnitKnots, UnitKnots);
        await Assert.That(!singular.TryEvaluateNormalDerivatives(.3, .6, out var failure)).IsEqualTo(native[0] == 1);
        await Assert.That(failure).IsEqualTo(default(SurfaceNormalDerivatives3d));

        await Assert.That(Bilinear(1, 1).TryEvaluateNormalDerivatives(.3, .6, out var regular)).IsTrue();
        await Assert.That(Bilinear(1, 1e-200).TryEvaluateNormalDerivatives(.3, .6, out var tiny)).IsTrue();
        await Assert.That(tiny.Normal.Subtract(regular.Normal).Length).IsLessThan(1e-13);
        await Assert.That(tiny.DerivativeUV.Subtract(regular.DerivativeUV).Length).IsLessThan(1e-12);
        await Assert.That(tiny.DerivativeVV.Subtract(regular.DerivativeVV).Length).IsLessThan(1e-12);
    }

    private static BSplineSurface Bilinear(double height, double scale) => new(1, 1,
        [default, new(0, scale, 0), new(scale, 0, 0), new(scale, scale, height * scale)], UnitKnots, UnitKnots);

    private static BSplineSurface Cylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(1, 0, 0), new(1, 0, 2), new(1, 1, 0), new(1, 1, 2), new(0, 1, 0), new(0, 1, 2)],
            [0, 0, 0, 1, 1, 1], UnitKnots, [1, 1, w, w, 1, 1]);
    }
}
