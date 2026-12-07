namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeInverseEvaluationTests
{
    /// <summary>Compares inverse coordinates and measured output-space residuals with the native calculation.</summary>
    [Test]
    [Arguments("bend-seam", 2)]
    [Arguments("bend-preferred", 1)]
    [Arguments("twist", 1)]
    [Arguments("affine", 1)]
    [Arguments("chain", 1)]
    [Arguments("chain-model", 1)]
    [Arguments("unbend-outside", 1)]
    public async Task Should_match_native_inverse_points_and_residuals(string scenario, int count)
    {
        var native = (await CurvatureSampleReference.Read())[$"volume-inverse-{scenario}"];
        var output = new Point3d(native[0], native[1], native[2]);
        var volume = CreateMap(scenario);
        var results = scenario switch
        {
            "chain-model" => volume.GetInverseModelPoints(output),
            "bend-preferred" => volume.GetInverseParameters(output, nearestTo: new(2, -2.5 * Math.PI, 1)),
            _ => volume.GetInverseParameters(output),
        };
        Array.Sort(results, (a, b) => a.Point.Y.CompareTo(b.Point.Y));
        await Assert.That(results.Length).IsEqualTo(count);
        await Assert.That(results.Length).IsEqualTo((native.Length - 3) / 4);
        for (var i = 0; i < results.Length; i++)
        {
            var candidate = results[i];
            var at = 3 + 4 * i;
            await VolumeCompositionFixture.Compare(candidate.Point, native, at);
            await Assert.That(candidate.Residual).IsEqualTo(native[at + 3]).Within(2e-11);
            var actual = scenario == "chain-model" ? volume.Map(candidate.Point) : volume.Evaluate(candidate.Point);
            await Assert.That(candidate.Residual).IsEqualTo(actual.OffsetFrom(output).Length).Within(2e-13);
        }
        if (scenario == "unbend-outside")
            await Assert.That(results[0].Residual).IsEqualTo(2.5 * Math.Tau).Within(2e-11);
    }

    /// <summary>Checks the requested source bounds before selecting between two seam candidates.</summary>
    [Test]
    public async Task Should_filter_the_seam_branches_in_source_coordinates()
    {
        var map = new BendVolume(Frame3d.Identity, 2.5, 1e-4);
        var seam = 2.5 * Math.PI;
        var target = map.Evaluate(new(2, seam, 1));
        var domain = new Bounds3d(1, -8, 0, 3, 0, 2);
        var results = map.GetInverseParameters(target, domain, new(2, seam, 1));
        await Assert.That(results.Length).IsEqualTo(1);
        await Assert.That(results[0].Point.Y).IsEqualTo(-seam).Within(2e-13);
        await Assert.That(map.GetInverseParameters(target, new(1, -5, 0, 3, 5, 2))).IsEmpty();
    }

    /// <summary>Verifies the singular affine result and the unbounded source extent.</summary>
    [Test]
    public async Task Should_report_no_candidate_for_a_singular_affine_map()
    {
        var singular = new AffineVolume(new(default, new(1, 0, 0), new(0, 1, 0), new Vector3d()));
        await Assert.That(singular.GetInverseParameters(new(1, 2, 3))).IsEmpty();
        var identity = new AffineVolume(Transform3d.Identity);
        var large = new Point3d(3e8, -1e9, 0);
        var result = identity.GetInverseParameters(large, Bounds3d.Unbounded);
        await Assert.That(result.Length).IsEqualTo(1);
        await Assert.That(result[0]).IsEqualTo(new VolumeInverseSolution(large, 0));
        await Assert.That(() => identity.GetInverseParameters(large, Bounds3d.Empty)).Throws<ArgumentOutOfRangeException>();
    }

    private static VolumeMap3d CreateMap(string scenario)
    {
        Frame3d.TryCreate(new(3, -2, 1.5), new(1, 0, 0), new(0, .8, -.6), out var frame);
        return scenario switch
        {
            "bend-seam" or "bend-preferred" => new BendVolume(Frame3d.Identity, 2.5, 1e-4),
            "unbend-outside" => new UnbendVolume(Frame3d.Identity, 2.5, 1e-4),
            "twist" => new TwistVolume(frame, 6),
            "affine" => new AffineVolume(new(new(2, -1, .5), new(1.5, .2, -.1), new(.45, 2, .25), new(.1, 0, .75))),
            _ => VolumeCompositionFixture.Create(),
        };
    }
}
