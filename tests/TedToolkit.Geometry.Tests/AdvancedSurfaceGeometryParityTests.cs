namespace TedToolkit.Geometry.Tests;

internal sealed class AdvancedSurfaceGeometryParityTests
{
    private static readonly double[] LinearKnots = [0, 0, 1, 1];

    [Test]
    public async Task Should_match_the_rational_tensor_sweeps_and_their_point_normal_grid()
    {
        var profile = new BSplineCurve(1, [new(1, 0, 0), new(1, 0, 2)], LinearKnots, [2, 1]);
        var arc = AdvancedSplineGeometryParityTests.Quarter();
        var swung = BSplineSurface.CreateSwung(profile, arc, 1.5);
        var translated = BSplineSurface.CreateTranslationalSweep(profile, arc);
        var native = await LoftCircleMatchingTests.ReadNative();
        foreach (var (key, surface) in new[] { ("swung", swung), ("translated", translated) })
        {
            var expected = native[$"advanced-{key}"];
            await Assert.That(surface.ControlPoints.Length * 4).IsEqualTo(expected.Length);
            for (var i = 0; i < surface.ControlPoints.Length; i++)
            {
                await Assert.That(surface.ControlPoints[i].OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 4 * i)).Length)
                    .IsLessThan(1e-12);
                await Assert.That(surface.Weights[i]).IsEqualTo(expected[4 * i + 3]).Within(1e-12);
            }
        }
        await CheckGrid(translated, [0, .17, 1], [0, .4, .7, 1], native["advanced-grid-rational"]);
    }

    [Test]
    public async Task Should_use_the_inward_normal_at_the_last_u_boundary_of_a_pole()
    {
        var pole = new BSplineSurface(1, 1, [new(1, 0, 0), new(1, 1, 0), new(0, 0, 1), new(0, 0, 1)], LinearKnots, LinearKnots);
        var native = await LoftCircleMatchingTests.ReadNative();
        await CheckGrid(pole, [0, .3, 1], [0, .6, 1], native["advanced-grid-pole"]);
    }

    [Test]
    public async Task Should_reject_invalid_grid_axes_and_avoid_partial_results_from_a_degenerate_surface()
    {
        var plane = Plane();
        await Assert.That(() => plane.TryEvaluatePointNormalGrid([], [0], out _)).Throws<ArgumentException>();
        await Assert.That(() => plane.TryEvaluatePointNormalGrid([.7, .3], [0], out _)).Throws<ArgumentException>();
        await Assert.That(() => plane.TryEvaluatePointNormalGrid([0], [double.NaN], out _)).Throws<ArgumentException>();
        await Assert.That(() => plane.TryEvaluatePointNormalGrid(new double[5000], new double[5000], out _)).Throws<ArithmeticException>();
        await Assert.That(() => plane.TryEvaluatePointNormalGrid([0], [0], out _, cancellationToken: new CancellationToken(true)))
            .Throws<OperationCanceledException>();
        var collapsed = new BSplineSurface(1, 1, [default, new(0, 1, 0), default, new(0, 1, 0)], LinearKnots, LinearKnots);
        await Assert.That(collapsed.TryEvaluatePointNormalGrid([0, .3], [0, 1], out var output)).IsFalse();
        await Assert.That(output).IsNull();
    }

    [Test]
    [Arguments("tangent", -.25, SurfaceExtensionMode.Tangent)]
    [Arguments("reflection", 1.25, SurfaceExtensionMode.Reflection)]
    [Arguments("natural", 1.25, SurfaceExtensionMode.MaximumContinuity)]
    [Arguments("ruled", -.25, SurfaceExtensionMode.Ruled)]
    public async Task Should_match_all_four_pinned_surface_parameter_extension_modes(string key, double parameter, SurfaceExtensionMode mode)
    {
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"advanced-surface-{key}"];
        var extension = Plane().ExtendToParameter(parameter, SurfaceParameterAxis.U, mode);
        await Assert.That(extension.DomainU.Start).IsEqualTo(expected[0]).Within(1e-12);
        await Assert.That(extension.DomainU.End).IsEqualTo(expected[1]).Within(1e-12);
        await Assert.That(extension.Evaluate(.3, .6).OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 2)).Length).IsLessThan(1e-10);
    }

    [Test]
    [Arguments("u", SurfaceParameterAxis.U)]
    [Arguments("v", SurfaceParameterAxis.V)]
    public async Task Should_match_open_skinning_along_both_parameter_axes(string key, SurfaceParameterAxis axis)
    {
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"advanced-skin-{key}"];
        var sections = Enumerable.Range(0, 4).Select(z => new BSplineCurve(1, [new(0, 0, z), new(1, .1 * z, z)], LinearKnots)).ToArray();
        var (skin, _) = BSplineSurface.CreateLoft(sections, new(axis, Degree: 2));
        var sites = new (double U, double V)[] { (0, 0), (.2, .4), (.7, .3), (1, 1) };
        for (var i = 0; i < sites.Length; i++)
        {
            var actual = skin.Evaluate(sites[i].U, sites[i].V);
            await Assert.That(actual.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 3 * i)).Length).IsLessThan(1e-10);
        }
    }

    private static BSplineSurface Plane() => new(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], LinearKnots, LinearKnots);

    private static async Task CheckGrid(BSplineSurface surface, double[] u, double[] v, double[] expected)
    {
        await Assert.That(surface.TryEvaluatePointNormalGrid(u, v, out var grid)).IsTrue();
        await Assert.That(grid!.Length).IsEqualTo(u.Length * v.Length);
        for (var i = 0; i < grid.Length; i++)
        {
            await Assert.That(grid[i].Point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 6 * i)).Length).IsLessThan(1e-12);
            await Assert.That(grid[i].Normal.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 6 * i + 3)).Length).IsLessThan(1e-11);
        }
    }
}
