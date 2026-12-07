namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeImageBoundsTests
{
    /// <summary>Compares the image enclosures with Rust for signed twists and bounded bend sectors.</summary>
    [Test]
    [Arguments("twist-short")]
    [Arguments("twist-negative")]
    [Arguments("twist-full")]
    [Arguments("twist-world")]
    [Arguments("bend-short")]
    [Arguments("bend-wide")]
    [Arguments("bend-radial-ray")]
    [Arguments("unbend-regular")]
    public async Task Should_match_pinned_enclosures(string scenario)
    {
        var map = Map(scenario);
        var parameters = ParameterBox(scenario);
        var bounds = map.GetImageBounds(parameters);
        var expected = (await CurvatureSampleReference.Read())[$"volume-box-{scenario}"];
        await Assert.That(expected[0]).IsEqualTo(1d);
        await VolumeCompositionFixture.Compare(bounds.AxisAligned.Min, expected, 1);
        await VolumeCompositionFixture.Compare(bounds.AxisAligned.Max, expected, 4);
        if (scenario is "twist-short" or "twist-negative" or "twist-full" or "bend-short" or "bend-wide")
            await CompareOriented(bounds.Oriented, expected);
        if (scenario == "bend-radial-ray")
        {
            await Assert.That(bounds.AxisAligned.X.BoundaryKind).IsEqualTo(IntervalBoundaryKind.UnboundedMaximum);
            await Assert.That(bounds.AxisAligned.Y.BoundaryKind).IsEqualTo(IntervalBoundaryKind.UnboundedMinimum);
        }
        else
            await Assert.That(EnclosesSamples(map, parameters, bounds)).IsTrue();
    }

    /// <summary>Checks the half-turn critical point when the requested bend range lies outside its primary period.</summary>
    [Test]
    public async Task Should_include_the_negative_radial_extremum()
    {
        var map = Map("bend-outside");
        var parameters = ParameterBox("bend-outside");
        var bounds = map.GetImageBounds(parameters);
        var expected = (await CurvatureSampleReference.Read())["volume-box-bend-outside"];
        await Assert.That(bounds.AxisAligned.Min.X).IsEqualTo(-3d).Within(2e-12);
        await Assert.That(expected[1]).IsGreaterThan(bounds.AxisAligned.Min.X);
        await VolumeCompositionFixture.Compare(bounds.AxisAligned.Max, expected, 4);
        await CompareOriented(bounds.Oriented, expected);
        await Assert.That(EnclosesSamples(map, parameters, bounds)).IsTrue();
    }

    /// <summary>Checks both signed angles at the cut and the nearest radius when it lies inside the transverse rectangle.</summary>
    [Test]
    [Arguments("unbend-cut", 1.25)]
    [Arguments("unbend-origin", 0d)]
    public async Task Should_enclose_unbend_discontinuities_and_interior_radial_minima(string scenario, double closestRadius)
    {
        var map = Map(scenario);
        var parameters = ParameterBox(scenario);
        var bounds = map.GetImageBounds(parameters);
        var expected = (await CurvatureSampleReference.Read())[$"volume-box-{scenario}"];
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(bounds.AxisAligned.Min.X).IsEqualTo(closestRadius).Within(2e-12);
        await Assert.That(bounds.AxisAligned.Min.Y).IsEqualTo(-2.5 * Math.PI).Within(2e-12);
        await Assert.That(bounds.AxisAligned.Max.Y).IsEqualTo(2.5 * Math.PI).Within(2e-12);
        await Assert.That(expected[2]).IsGreaterThan(bounds.AxisAligned.Min.Y);
        await Assert.That(expected[5]).IsLessThan(bounds.AxisAligned.Max.Y);
        await Assert.That(expected[4]).IsEqualTo(bounds.AxisAligned.Max.X).Within(2e-12);
        if (scenario == "unbend-origin")
            await Assert.That(expected[1]).IsGreaterThan(bounds.AxisAligned.Min.X);
        await Assert.That(EnclosesSamples(map, parameters, bounds)).IsTrue();
    }

    /// <summary>Checks the oriented enclosures through two differently placed maps against native model-space samples.</summary>
    [Test]
    public async Task Should_enclose_native_chain_samples()
    {
        var map = Map("twist-world").Then(Map("bend-short"));
        var parameters = new Bounds3d(1, .1, .3, 2.5, .8, .7);
        var bounds = map.GetImageBounds(parameters);
        var samples = (await CurvatureSampleReference.Read())["volume-box-chain-nodes"];
        var enclosed = true;
        for (var i = 0; i < samples.Length; i += 3)
        {
            var point = new Point3d(samples[i], samples[i + 1], samples[i + 2]);
            enclosed &= bounds.AxisAligned.Contains(point, 2e-12) && bounds.Oriented.Contains(point, 2e-12);
        }
        await Assert.That(enclosed).IsTrue();
        await Assert.That(EnclosesSamples(map, parameters, bounds)).IsTrue();
    }

    /// <summary>Checks that the limiting ray keeps its fixed transverse coordinate.</summary>
    [Test]
    public async Task Should_keep_zero_width_on_an_unbounded_axial_ray()
    {
        var map = new BendVolume(Frame3d.Identity, 2.5);
        var parameters = new Bounds3d(new(1, ParameterInterval.Unbounded.Max), new(0), new(2, 5));
        var bounds = map.GetImageBounds(parameters);
        await Assert.That(bounds.AxisAligned).IsEqualTo(parameters);
        await Assert.That(bounds.Oriented.Intervals).IsEqualTo(parameters);
    }

    private static VolumeMap3d Map(string name)
    {
        var frame = Frame3d.Identity;
        if (name == "twist-world")
            _ = Frame3d.TryCreate(new(3, -2, 1.5), new(1, 0, 0), new(0, .8, -.6), out frame);
        if (name.StartsWith("twist", StringComparison.Ordinal))
            return new TwistVolume(frame, name == "twist-negative" ? -6 : 6);
        return name.StartsWith("bend", StringComparison.Ordinal) ? new BendVolume(frame, 2.5, 1e-4) :
            new UnbendVolume(frame, 2.5, 1e-4);
    }

    private static Bounds3d ParameterBox(string name) => name switch
    {
        "twist-full" => new(1, -1, -2, 3, 1.7, 7),
        "bend-short" => new(1.2, 1.25, -1, 3, 4.75, 2),
        "bend-wide" => new(1.2, -5.5, -1, 3, 6.25, 2),
        "bend-outside" => new(1.2, 6.25, -1, 3, 9.25, 2),
        "bend-radial-ray" => new(1.2, -3, -1, ParameterInterval.Unbounded.Max, -.5, 2),
        "unbend-regular" => new(1.25, .4, -1, 3, 1.7, 2),
        "unbend-cut" => new(-3, -1, -1, -1.25, 1.7, 2),
        "unbend-origin" => new(-2, -1.2, -1, 3, 1.7, 2),
        _ => new(1, -1, -.4, 3, 1.7, 1.9),
    };

    private static bool EnclosesSamples(VolumeMap3d map, Bounds3d parameters, VolumeImageBounds bounds)
    {
        const int divisions = 14;
        for (var i = 0; i <= divisions; i++)
        for (var j = 0; j <= divisions; j++)
        for (var k = 0; k <= divisions; k++)
        {
            var point = map.Evaluate(parameters.Evaluate((double)i / divisions, (double)j / divisions, (double)k / divisions));
            if (!bounds.AxisAligned.Contains(point, 2e-12) || !bounds.Oriented.Contains(point, 2e-12))
                return false;
        }
        return true;
    }

    private static async Task CompareOriented(PseudoBox3d oriented, double[] expected)
    {
        for (var i = 0; i < 3; i++)
        {
            await VolumeCompositionFixture.Compare(oriented.GetBasis(i).AsPoint(), expected, 7 + 3 * i);
            var axis = oriented.GetInterval(i);
            await Assert.That(axis.Min).IsEqualTo(expected[16 + 2 * i]).Within(2e-12);
            await Assert.That(axis.Max).IsEqualTo(expected[17 + 2 * i]).Within(2e-12);
        }
    }
}
