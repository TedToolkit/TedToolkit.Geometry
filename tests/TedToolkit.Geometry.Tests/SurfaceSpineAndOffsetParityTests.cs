namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSpineAndOffsetParityTests
{
    private static readonly double[] UnitKnots = [0, 0, 1, 1];

    [Test]
    [Arguments("positive", .55)]
    [Arguments("negative", -.25)]
    public async Task Should_match_sampled_offset_partial_magnitudes_on_rational_patches(string key, double distance)
    {
        var source = SurfaceSkinAndExtensionParityTests.CreatePatch(true);
        var actual = source.EstimateOffsetSecondPartialMagnitudes(distance);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"offset-partials-{key}"];
        await Assert.That(actual.UU).IsEqualTo(expected[0]).Within(1e-10);
        await Assert.That(actual.UV).IsEqualTo(expected[1]).Within(1e-10);
        await Assert.That(actual.VV).IsEqualTo(expected[2]).Within(1e-10);
    }

    [Test]
    [Arguments("left", SurfaceBoundarySides.MinimumU)]
    [Arguments("top", SurfaceBoundarySides.MaximumV)]
    public async Task Should_match_rational_cross_boundary_strips_and_reject_mismatched_knots(string key, SurfaceBoundarySides side)
    {
        var source = new BSplineCurve(1, [new(0, 0, 0), new(0, 1, 0)], UnitKnots, [1, 1.5]);
        var field = Line(new(1, 0, 0), new(2, 0, 1));
        var native = await LoftCircleMatchingTests.ReadNative();
        var strip = BSplineSurface.CreateCrossBoundaryDerivativeStrip(source, field, side);
        var expected = native[$"derivative-strip-{key}"];
        await Assert.That(strip.ControlPoints.Length * 4).IsEqualTo(expected.Length);
        for (var i = 0; i < strip.ControlPoints.Length; i++)
        {
            var weight = strip.Weights[i];
            var point = strip.ControlPoints[i];
            var numerator = new Vector3d(point.X * weight, point.Y * weight, point.Z * weight);
            await Assert.That(weight).IsEqualTo(expected[4 * i + 3]);
            await Assert.That(numerator.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 4 * i)).Length).IsLessThan(1e-12);
        }
        var wrongChart = field.Reparameterize(new(0, 2));
        await Assert.That(native["derivative-strip-mismatch"][0]).IsEqualTo(1);
        await Assert.That(() => BSplineSurface.CreateCrossBoundaryDerivativeStrip(source, wrongChart, side)).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("none", SpineLoftDerivatives.None, 2, SurfaceParameterAxis.V)]
    [Arguments("ends", SpineLoftDerivatives.Endpoints, 3, SurfaceParameterAxis.U)]
    [Arguments("all", SpineLoftDerivatives.AllSections, 3, SurfaceParameterAxis.U)]
    public async Task Should_match_spine_skin_modes_for_world_space_sections(string key,
        SpineLoftDerivatives derivatives, int degree, SurfaceParameterAxis axis)
    {
        var spine = Line(default, new(0, 0, 2));
        var sections = Enumerable.Range(0, 3).Select(i => Line(new(0, 0, i), new(1, 0, i))).ToArray();
        var (skin, _) = BSplineSurface.CreateSpineLoft(sections, spine, [0, .5, 1],
            new(axis, degree, derivatives, AlignSections: false, AssumeCompatibleSections: true));
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"spine-skin-{key}"];
        var sites = new (double T, double Across)[] { (.12, .3), (.5, .8), (.92, .7) };
        for (var i = 0; i < sites.Length; i++)
        {
            var (point, tangent) = SurfaceSkinAndExtensionParityTests.SampleSkin(skin, axis == SurfaceParameterAxis.U, sites[i].T, sites[i].Across);
            await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 6 * i)).Length).IsLessThan(1e-11);
            await Assert.That(tangent.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 6 * i + 3)).Length).IsLessThan(1e-10);
        }
    }

    private static BSplineCurve Line(Point3d first, Point3d last) => new(1, [first, last], UnitKnots);
}
