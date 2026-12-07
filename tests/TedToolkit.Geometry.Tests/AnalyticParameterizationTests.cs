using static TedToolkit.Geometry.AnalyticParameterizationIssues;

namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticParameterizationTests
{
    /// <summary>Compares generator, sweep, and conic differential checks after native-style control-net edits.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_find_native_conic_parameterization_defects(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"analytic-surface-parameterization-{scenario}"];
        var height = scenario == 4 ? 1.3e-5 : 3;
        var radius = scenario == 4 ? 1d : 2d;
        var slopeAngle = Math.Atan2(scenario == 4 ? 2.65 : -1, height);
        var form = SurfaceSplineForm.Create(new ConeFaceLabel(Frame3d.Identity, radius, slopeAngle), new(0, 0, Math.Tau, height));
        var candidate = scenario switch
        {
            1 => form.Spline.Transform(Transform3d.Identity.Translate(new(.01, 0, 0))),
            2 => ShiftInteriorAngularRows(form.Spline),
            3 => form.Spline.ReverseU(),
            _ => form.Spline,
        };

        var check = form.CheckParameterization(candidate);

        await Assert.That(check.Issues.HasFlag(GeneratorPoint)).IsEqualTo(native[0] != 0);
        // Compare the same sweep sample even when the native report skips it.
        await Assert.That(check.Issues.HasFlag(SweepPoint)).IsEqualTo(native[1] != 0 || native[4] > 1e-8);
        await Assert.That(check.Issues.HasFlag(SweepDirection)).IsEqualTo(native[2] != 0);
        await Assert.That(check.Issues.HasFlag(GeneratorScale)).IsEqualTo(native[3] != 0);
        await Assert.That(check.Issues & (SupportDomain | GeneratorKnots | SweepKnots)).IsEqualTo(None);
        await Assert.That(check.AtAnalyticParameters.HasValue).IsTrue();
        if (scenario is 0 or 4)
            await Assert.That(check.MaximumGap!.Value).IsLessThan(1e-12);
        if (scenario == 1)
            await Assert.That(check.MaximumGap!.Value).IsEqualTo(.01).Within(1e-13);
    }

    /// <summary>Checks knot and domain diagnostics independently of shape-preserving changes to the spline.</summary>
    [Test]
    public async Task Should_report_changed_knots_and_domains_in_the_mapped_chart()
    {
        var form = SurfaceSplineForm.Create(new CylinderFaceLabel(Frame3d.Identity, 2), new(.9, 0, .9 + Math.Tau, 3));
        var original = form.CheckParameterization();
        await Assert.That(form.AnalyticChart.Domain).IsEqualTo(new Bounds2d(.9, 0, .9 + Math.Tau, 3));
        await Assert.That(original.Issues).IsEqualTo(None);

        var profileElevated = form.CheckParameterization(form.Spline.ElevateDegreeV(2));
        var sweepElevated = form.CheckParameterization(form.Spline.ElevateDegreeU(3));
        var newDomain = form.CheckParameterization(form.Spline.Reparameterize(new(0, 0, 4, 6)));
        await Assert.That(profileElevated.Issues).IsEqualTo(GeneratorKnots);
        await Assert.That(sweepElevated.Issues).IsEqualTo(SweepKnots);
        await Assert.That(newDomain.Issues).IsEqualTo(SupportDomain | GeneratorKnots);
        await Assert.That(newDomain.MaximumGap).IsNull();
        await Assert.That(() => form.CheckParameterization(cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Checks the axial generator speed on a spline stretched independently of its analytic cone.</summary>
    [Test]
    public async Task Should_report_a_mismatched_cone_generator_speed()
    {
        var form = SurfaceSplineForm.Create(new ConeFaceLabel(Frame3d.Identity, 2, -.2), new(.1, 0, 1, 3));
        var scaled = form.Spline.Transform(new(default, new(1, 0, 0), new(0, 1, 0), new(0, 0, 1.1)));
        var check = form.CheckParameterization(scaled);
        await Assert.That(check.Issues).IsEqualTo(GeneratorScale | GeneratorPoint | SweepPoint);
        await Assert.That(check.MaximumGap!.Value).IsEqualTo(.3).Within(1e-12);
    }

    /// <summary>Checks the parameter order and extension of a line-profile revolution.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_validate_extended_line_profiles_in_both_axis_orders(bool profileFirst)
    {
        var generator = new LineSegment3d(new(2, 0, 0), new(2, 0, 2));
        var revolution = new PlacedRevolutionSurface3d(generator, default, new(0, 0, 1), Transform3d.Identity,
            profileParameterFirst: profileFirst);
        var chart = profileFirst ? new Bounds2d(-.2, .3, 1.5, 1.2) : new(.3, -.2, 1.2, 1.5);
        var form = SurfaceSplineForm.Create(new RevolutionFaceLabel(revolution), chart);
        var check = form.CheckParameterization();
        await Assert.That(check.Issues).IsEqualTo(None);
        await Assert.That(check.MaximumGap!.Value).IsLessThan(1e-12);
    }

    private static BSplineSurface ShiftInteriorAngularRows(BSplineSurface spline)
    {
        var controls = spline.ControlPoints.ToArray();
        for (var u = 1; u < spline.ControlPointCountU - 1; u++)
            for (var v = 0; v < spline.ControlPointCountV; v++)
            {
                var index = u * spline.ControlPointCountV + v;
                controls[index] = controls[index].Along(new(1, 0, 0), .01);
            }
        return new(spline.DegreeU, spline.DegreeV, controls, spline.KnotsU, spline.KnotsV, spline.Weights);
    }
}
