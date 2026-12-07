namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceInVolumeEvaluationTests
{
    /// <summary>Compares polynomial and rational surface jets, source-domain clamping, and the oriented normal.</summary>
    [Test]
    [Arguments("parameters", VolumeInputSpace.Parameters, false, 3.1, .3)]
    [Arguments("model", VolumeInputSpace.Model, true, 3.6, -.4)]
    [Arguments("clamped", VolumeInputSpace.Model, true, 5.7, -1.4)]
    public async Task Should_lift_the_source_surface_partials(string scenario, VolumeInputSpace space,
        bool rational, double u, double v)
    {
        var surface = new SurfaceInVolume3d(CreateSurface(rational), new(2, -1, 5, 1.5), VolumeCompositionFixture.Create(), space);
        var native = (await CurvatureSampleReference.Read())[$"volume-surface-{scenario}"];
        var partials = new Vector3d[9];
        await VolumeCompositionFixture.Compare(surface.EvaluateDerivatives(u, v, 3, partials), native);
        for (var i = 0; i < partials.Length; i++)
            await VolumeCompositionFixture.Compare(partials[i].AsPoint(), native, 3 * (i + 1));
        await Assert.That(surface.TryEvaluateNormal(u, v, out var normal)).IsTrue();
        await VolumeCompositionFixture.Compare(normal.AsPoint(), native, 30);
        if (scenario == "clamped")
            await Assert.That(surface.Evaluate(u, v)).IsEqualTo(surface.Evaluate(5, -1));
        if (scenario == "model")
        {
            const double step = 1e-5;
            var left = new Vector3d[5];
            var right = new Vector3d[5];
            surface.EvaluateDerivatives(u - step, v, 2, left);
            surface.EvaluateDerivatives(u + step, v, 2, right);
            var mixed = right[3].Subtract(left[3]).Divide(2 * step);
            await Assert.That(mixed.Subtract(partials[7]).Length).IsLessThan(2e-8);
        }
    }

    private static ISurface3d CreateSurface(bool rational)
    {
        var points = new Point3d[9];
        var controls = new HomogeneousPoint3d[points.Length];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            var index = 3 * i + j;
            var point = new Point3d(1.4 + .55 * i + .25 * j, -.35 + .65 * j + .11 * i * j,
                .2 * i * i + .17 * j * j + .09 * i * j);
            var weight = 1 + .3 * i + .11 * j;
            points[index] = point;
            controls[index] = new(new(point.X * weight, point.Y * weight, point.Z * weight), weight);
        }
        ReadOnlySpan<double> knotsU = [2, 2, 2, 5, 5, 5];
        ReadOnlySpan<double> knotsV = [-1, -1, -1, 1.5, 1.5, 1.5];
        return rational
            ? new HomogeneousBSplineSurface(2, 2, controls, knotsU, knotsV)
            : new BSplineSurface(2, 2, points, knotsU, knotsV);
    }
}
