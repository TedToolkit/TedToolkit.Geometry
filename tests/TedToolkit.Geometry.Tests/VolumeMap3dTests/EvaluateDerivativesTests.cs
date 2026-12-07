namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeMapEvaluationTests
{
    /// <summary>Compares the oriented position, every partial through third order, and model-space mapping with Rust.</summary>
    [Test]
    [Arguments("twist", false, 2d, -.75, 1.2)]
    [Arguments("twist-left", true, .25, 2d, -1.7)]
    [Arguments("twist-axis", false, 0d, 0d, 4d)]
    [Arguments("bend", true, 3.25, -1.75, 2d)]
    [Arguments("bend-seam", false, 3.25, -2.5 * Math.PI, 1d)]
    [Arguments("unbend", true, 2.5, -1.75, 2d)]
    [Arguments("unbend-left", false, -2.5, 1.75, 2d)]
    public async Task Should_match_pinned_volume_maps(string name, bool tilted, double u, double v, double w)
    {
        var frame = Frame3d.Identity;
        if (tilted)
            _ = Frame3d.TryCreate(new(3, -2, 1.5), new(1, 0, 0), new(0, .8, -.6), out frame);
        VolumeMap3d map = name switch
        {
            "twist-left" => new TwistVolume(frame, -7),
            "twist" or "twist-axis" => new TwistVolume(frame, 7),
            "bend" or "bend-seam" => new BendVolume(frame, 2.5, 1e-4),
            _ => new UnbendVolume(frame, 2.5, 1e-4),
        };
        var parameters = new Point3d(u, v, w);
        var references = await CurvatureSampleReference.Read();
        var native = references[$"volume-map-{name}-jet"];
        var partials = new Vector3d[20];
        partials[^1] = new(2, 3, 4);
        var position = map.EvaluateDerivatives(parameters, 3, partials);
        await ComparePoint(position, native, 0);
        for (var i = 0; i < partials.Length - 1; i++)
            await ComparePoint(partials[i].AsPoint(), native, 3 * (i + 1));
        await Assert.That(partials[^1]).IsEqualTo(new Vector3d(2, 3, 4));

        var evaluated = map.EvaluateWithDerivatives(parameters);
        await Assert.That(evaluated.Point).IsEqualTo(position);
        await Assert.That(evaluated.DerivativeU).IsEqualTo(partials[9]);
        await Assert.That(evaluated.DerivativeV).IsEqualTo(partials[3]);
        await Assert.That(evaluated.DerivativeW).IsEqualTo(partials[0]);
        await ComparePoint(map.Map(frame.ToWorld(parameters)), references[$"volume-map-{name}-world"], 0);

        var inverse = map.GetInverseParameterGuesses(position).OrderBy(point => point.Y).ToArray();
        var expected = references[$"volume-map-{name}-inverse"];
        await Assert.That(inverse.Length * 3).IsEqualTo(expected.Length);
        for (var i = 0; i < inverse.Length; i++)
        {
            await ComparePoint(inverse[i], expected, 3 * i);
            await ComparePoint(map.Evaluate(inverse[i]), native, 0);
        }

        var domain = references[$"volume-map-{name}-domain"];
        await ComparePoint(map.ParameterDomain.Min, domain, 0);
        await ComparePoint(map.ParameterDomain.Max, domain, 3);
        if (map is TwistVolume)
            await Assert.That(evaluated.DerivativeU.Dot(evaluated.DerivativeV.Cross(evaluated.DerivativeW)))
                .IsEqualTo(1d).Within(2e-13);
    }

    private static async Task ComparePoint(Point3d point, double[] values, int offset)
    {
        await Assert.That(point.X).IsEqualTo(values[offset]).Within(2e-12);
        await Assert.That(point.Y).IsEqualTo(values[offset + 1]).Within(2e-12);
        await Assert.That(point.Z).IsEqualTo(values[offset + 2]).Within(2e-12);
    }
}
