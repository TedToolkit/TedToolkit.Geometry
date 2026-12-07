namespace TedToolkit.Geometry.Tests;

internal sealed class ConditionedSurfaceOffsetParityTests
{
    private static readonly Bounds2d RetimedDomain = new(new ParameterInterval(20, 60), new ParameterInterval(-2, 3));
    private static readonly double[] CubicKnots = [0, 0, 0, 0, 1, 1, 1, 1];
    private static readonly (double U, double V)[] RegularSites = [(0, 0), (.21, .35), (.49, .7), (.82, .61), (1, 1)];
    private static readonly SplineSurfaceOffsetOptions Conditioned = new(ClassificationTolerance: 1e-6, ConditionSampling: true);
    private static readonly SplineSurfaceOffsetOptions NormalizeExtrusion = new(ClassificationTolerance: 1e-6, NormalizeExtrusionDirection: true);

    [Test]
    [Arguments("u", true, .25)]
    [Arguments("v", false, -.25)]
    public async Task Should_match_conditioned_sampling_on_slivers_in_both_axes(string key, bool sliverInU, double distance)
    {
        const double tolerance = 1e-4;
        var source = Saddle().InsertKnotU(.5, 3).InsertKnotU(.500001, 3).Reparameterize(RetimedDomain);
        if (!sliverInU)
            source = source.SwapUV();
        var offset = source.ApproximateOffset(distance, tolerance, SurfaceOffsetParameterization.Inherited, Conditioned);
        var native = (await LoftCircleMatchingTests.ReadNative())[$"offset-sliver-{key}"];
        var sites = new[] { 0d, .21, .5, .5000005, .500001, .82, 1d }
            .Select(value => sliverInU ? (value, .47) : (.47, value)).ToArray();
        await CheckFit(source, offset, distance, sites, native, tolerance);
        for (var i = 0; i <= 12; i++)
            for (var j = 0; j <= 8; j++)
                await CheckNormalDisplacement(source, offset, distance, i / 12d, j / 8d, tolerance);
    }

    [Test]
    public async Task Should_honor_distinct_inherited_degrees_and_bound_the_grid()
    {
        const double tolerance = 5e-4;
        var source = Saddle();
        var result = source.ApproximateOffset(.2, tolerance, SurfaceOffsetParameterization.Inherited,
            Conditioned with { DegreeU = 2, DegreeV = 4 });
        var native = await LoftCircleMatchingTests.ReadNative();
        await CheckFit(source, result, .2, RegularSites, native["offset-explicit-degrees"], tolerance);
        await Assert.That(result.DegreeU).IsEqualTo(2);
        await Assert.That(result.DegreeV).IsEqualTo(4);
        await Assert.That(native["offset-insufficient-grid-budget"][0]).IsEqualTo(1);
        await Assert.That(() => source.ApproximateOffset(.2, tolerance, SurfaceOffsetParameterization.Inherited,
            Conditioned with { DegreeU = 9000, DegreeV = 9000 })).Throws<ArithmeticException>();
        await Assert.That(() => source.ApproximateOffset(.2, tolerance, SurfaceOffsetParameterization.Inherited,
            Conditioned, new CancellationToken(true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("long-u", SurfaceParameterAxis.U, 100d, 1e-8)]
    [Arguments("short-v", SurfaceParameterAxis.V, .1, 1e-8)]
    [Arguments("oblique-v", SurfaceParameterAxis.V, .1, 1e-3)]
    public async Task Should_match_length_independent_extrusion_alignment_and_refuse_oblique_shortcuts(string key,
        SurfaceParameterAxis axis, double length, double tilt)
    {
        var profile = new BSplineCurve(3, [default, new(1, 2, 0), new(3, 1, 0), new(4, 0, 0)], CubicKnots);
        var displacement = new Vector3d(tilt, 0, 1).Scale(length / double.Hypot(tilt, 1));
        var source = BSplineSurface.CreateExtrusion(profile, displacement, axis).Reparameterize(RetimedDomain);
        var result = source.ApproximateOffset(.1, 1e-4, SurfaceOffsetParameterization.Inherited, NormalizeExtrusion);
        var native = (await LoftCircleMatchingTests.ReadNative())[$"offset-extrusion-{key}"];
        await CheckFit(source, result, .1, RegularSites, native, 1e-4);
    }

    [Test]
    [Arguments("u", false)]
    [Arguments("v", true)]
    public async Task Should_match_revolved_cylinder_offsets_and_keep_the_angular_axis(string key, bool swap)
    {
        var profile = new BSplineCurve(1, [new(2, 0, 0), new(2, 0, 3)], [0, 0, 1, 1]);
        var source = BSplineSurface.CreateRevolution(profile, default, new(0, 0, 1), Math.PI / 2);
        if (swap)
            source = source.SwapUV();
        var offset = source.ApproximateOffset(.25, 1e-4, SurfaceOffsetParameterization.Inherited,
            new(ClassificationTolerance: 1e-6));
        var native = (await LoftCircleMatchingTests.ReadNative())[$"offset-cylinder-{key}"];
        await CheckFit(source, offset, .25, RegularSites, native, 1e-9);
    }

    private static BSplineSurface Saddle()
    {
        var points = new Point3d[16];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                points[4 * i + j] = new(i, j, .2 * i * i - .1 * j * j + .05 * i * j);
        return new(3, 3, points, CubicKnots, CubicKnots);
    }

    private static async Task CheckFit(BSplineSurface source, BSplineSurface result, double distance,
        (double U, double V)[] sites, double[] expected, double tolerance)
    {
        await Assert.That(result.DegreeU).IsEqualTo((int)expected[0]);
        await Assert.That(result.DegreeV).IsEqualTo((int)expected[1]);
        await Assert.That(result.DomainU.Start).IsEqualTo(expected[2]).Within(1e-12);
        await Assert.That(result.DomainU.End).IsEqualTo(expected[3]).Within(1e-12);
        await Assert.That(result.DomainV.Start).IsEqualTo(expected[4]).Within(1e-12);
        await Assert.That(result.DomainV.End).IsEqualTo(expected[5]).Within(1e-12);
        for (var i = 0; i < sites.Length; i++)
        {
            var (fractionU, fractionV) = sites[i];
            var u = double.Lerp(source.DomainU.Start, source.DomainU.End, fractionU);
            var v = double.Lerp(source.DomainV.Start, source.DomainV.End, fractionV);
            await Assert.That(result.Evaluate(u, v).OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 6 + 3 * i)).Length)
                .IsLessThan(2 * tolerance);
            await CheckNormalDisplacement(source, result, distance, fractionU, fractionV, tolerance);
        }
    }

    private static async Task CheckNormalDisplacement(BSplineSurface source, BSplineSurface fit, double distance,
        double fractionU, double fractionV, double tolerance)
    {
        var u = double.Lerp(source.DomainU.Start, source.DomainU.End, fractionU);
        var v = double.Lerp(source.DomainV.Start, source.DomainV.End, fractionV);
        await Assert.That(source.TryEvaluateNormal(u, v, out var normal)).IsTrue();
        var reference = source.Evaluate(u, v).Along(normal, distance);
        await Assert.That(fit.Evaluate(u, v).OffsetFrom(reference).Length).IsLessThan(tolerance);
    }
}
