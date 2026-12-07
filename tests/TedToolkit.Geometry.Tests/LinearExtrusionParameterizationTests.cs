namespace TedToolkit.Geometry.Tests;

internal sealed class LinearExtrusionParameterizationTests
{
    private static readonly Bounds2d Domain = new(0, -.5, 1, 2);

    /// <summary>Compares changes to the profile and translation axes that preserve the swept positions.</summary>
    [Test]
    [Arguments(0, false)]
    [Arguments(1, true)]
    [Arguments(2, false)]
    [Arguments(3, true)]
    [Arguments(4, true)]
    [Arguments(5, true)]
    public async Task Should_compare_only_the_native_profile_axis_layout(int scenario, bool changed)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-profile-layout-{scenario}"];
        var profile = new BSplineCurve(2, [default, new(1, 1, 0), new(2, 1, 0), new(3, 0, 0)], [0, 0, 0, .4, 1, 1, 1]);
        var extrusion = new LinearExtrusionSurface3d(profile, new(0, 0, 1));
        var spline = extrusion.ToSplineForm(Domain);
        var candidate = scenario switch
        {
            1 => spline.InsertKnotU(.7),
            2 => spline.InsertKnotV(.75),
            3 => spline.InsertKnotU(.4),
            4 => spline.ElevateDegreeU(3),
            5 => spline.SwapUV().InsertKnotV(.7).SwapUV(),
            _ => spline,
        };

        await Assert.That(native[0] != 0).IsEqualTo(changed);
        await Assert.That(native[1]).IsEqualTo(0);
        await Assert.That(extrusion.CheckGeometry(Domain, candidate)).IsEqualTo(changed
            ? LinearExtrusionGeometryIssues.SplineGeneratorKnots : LinearExtrusionGeometryIssues.None);
        await Assert.That(candidate.Evaluate(.37, .75).OffsetFrom(spline.Evaluate(.37, .75)).Length).IsLessThan(1e-12);
    }

    /// <summary>Checks that near-equal values cannot hide a change in the exact multiplicities.</summary>
    [Test]
    public async Task Should_distinguish_a_close_pair_of_knots_from_a_double_knot()
    {
        var profile = new BSplineCurve(2, [default, new(1, 1, 0), new(2, 1, 0), new(3, 0, 0), new(4, 1, 0)],
            [0, 0, 0, .4, .4, 1, 1, 1]);
        var extrusion = new LinearExtrusionSurface3d(profile, new(0, 0, 1));
        var form = extrusion.ToSplineForm(Domain);
        var knots = form.KnotsU.ToArray();
        knots[3] += 3e-13;
        knots[4] = knots[3];
        var displacedDouble = new BSplineSurface(2, 1, form.ControlPoints, knots, form.KnotsV);
        knots[4] += 3e-13;
        var closePair = new BSplineSurface(2, 1, form.ControlPoints, knots, form.KnotsV);

        await Assert.That(extrusion.CheckGeometry(Domain, displacedDouble)).IsEqualTo(LinearExtrusionGeometryIssues.None);
        await Assert.That(extrusion.CheckGeometry(Domain, closePair)).IsEqualTo(LinearExtrusionGeometryIssues.SplineGeneratorKnots);
    }

    /// <summary>Compares exact conversions of a cubic Hermite and rational homogeneous profiles.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_match_the_native_extrusion_of_an_exact_spline_profile(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-exact-profile-{Math.Min(scenario, 2)}"];
        ICurve3d profile;
        if (scenario < 2)
            profile = new HermiteCurve3d(default, new(2, 4, 0), new(2, 0, 0), new(2, -4, 0));
        else
        {
            var sign = scenario == 2 ? 1 : -1;
            profile = new HomogeneousBSplineCurve(2,
                [new(default, sign), new(new(2 * sign, 2 * sign, 0), 2 * sign), new(new(8 * sign, 0, 0), 4 * sign)],
                [0, 0, 0, 1, 1, 1]);
        }
        var extrusion = new LinearExtrusionSurface3d(profile, scenario == 1 ? new(1, 0, 0) : new(0, 0, 1));
        var form = extrusion.ToSplineForm(Domain);
        var bounded = new Bounds2d(.2, -.5, .45, 2);
        var segment = extrusion.ToSplineForm(bounded);
        var nativePoint = new Point3d(native[3], native[4], native[5]);
        var nativeU = new Vector3d(native[6], native[7], native[8]);
        var nativeV = new Vector3d(native[9], native[10], native[11]);

        await Assert.That(native[0] != 0).IsEqualTo(scenario == 1);
        await Assert.That(native[1]).IsEqualTo(0);
        await Assert.That(native[2]).IsEqualTo(0);
        await Assert.That(extrusion.CheckGeometry(Domain, form)).IsEqualTo(scenario == 1
            ? LinearExtrusionGeometryIssues.ParallelProfileTangent : LinearExtrusionGeometryIssues.None);
        await Assert.That(extrusion.CheckGeometry(bounded, segment)).IsEqualTo(LinearExtrusionGeometryIssues.None);
        await Assert.That(segment.ActiveSurfaceBounds).IsEqualTo(bounded);
        foreach (var sample in new[] { extrusion.EvaluateWithDerivatives(.37, .75), form.EvaluateWithDerivatives(.37, .75),
                     segment.EvaluateWithDerivatives(.37, .75) })
        {
            await Assert.That(sample.Point.OffsetFrom(nativePoint).Length).IsLessThan(1e-12);
            await Assert.That(sample.DerivativeU.Subtract(nativeU).Length).IsLessThan(1e-12);
            await Assert.That(sample.DerivativeV.Subtract(nativeV).Length).IsLessThan(1e-12);
        }
    }

    /// <summary>Preserves the explicit rejection of an exact form with zero or mixed weights.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(-1)]
    public async Task Should_refuse_profiles_that_cannot_convert_to_positive_weights(int middleWeight)
    {
        var profile = new HomogeneousBSplineCurve(2,
            [new(default, 1), new(new(1, 1, 0), middleWeight), new(new(2, 0, 0), 1)],
            [0, 0, 0, 1, 1, 1]);
        var extrusion = new LinearExtrusionSurface3d(profile, new(0, 0, 1));
        await Assert.That(() => extrusion.ToSplineForm(Domain)).Throws<NotSupportedException>();
    }
}
