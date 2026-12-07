namespace TedToolkit.Geometry.Tests;

internal sealed class PolynomialGapJetTests
{
    [Test]
    public async Task Should_enclose_mixed_partials_over_nonuniform_knot_spans()
    {
        var points = new Point3d[30];
        for (var i = 0; i < 6; i++)
        for (var j = 0; j < 5; j++)
            points[i * 5 + j] = new(i + .02 * j * j, j + .03 * i * i, .1 * i * j * (i - j));
        var surface = new BSplineSurface(3, 2, points, [0, 0, 0, 0, .2, .75, 1, 1, 1, 1],
            [0, 0, 0, .15, .15, 1, 1, 1]);
        var u = new RoundedInterval(.08, .91);
        var v = new RoundedInterval(.19, .86);
        var bounded = SurfaceCertification.TryReadGapSurfaceJet(surface, u, v, 2, out var jet, useDifferenceNets: true);
        await Assert.That(bounded).IsTrue();
        var partials = new Vector3d[5];
        for (var i = 0; i <= 13; i++)
        for (var j = 0; j <= 11; j++)
        {
            var point = surface.EvaluateDerivatives(double.Lerp(u.Low, u.High, i / 13d),
                double.Lerp(v.Low, v.High, j / 11d), 2, partials);
            await Check(jet.Position, point.OffsetFrom(default));
            await Check(jet.V, partials[0]);
            await Check(jet.VV, partials[1]);
            await Check(jet.U, partials[2]);
            await Check(jet.UV, partials[3]);
            await Check(jet.UU, partials[4]);
        }

        var crossesCrease = SurfaceCertification.TryReadGapSurfaceJet(surface, u, new(.1, .2), 2, out _, useDifferenceNets: true);
        await Assert.That(crossesCrease).IsFalse();
    }

    private static async Task Check(RoundedVector3d bounds, Vector3d value)
    {
        const double sampleRoundoff = 1e-12;
        await Assert.That(value.X).IsBetween(bounds.X.Low - sampleRoundoff, bounds.X.High + sampleRoundoff);
        await Assert.That(value.Y).IsBetween(bounds.Y.Low - sampleRoundoff, bounds.Y.High + sampleRoundoff);
        await Assert.That(value.Z).IsBetween(bounds.Z.Low - sampleRoundoff, bounds.Z.High + sampleRoundoff);
    }
}
