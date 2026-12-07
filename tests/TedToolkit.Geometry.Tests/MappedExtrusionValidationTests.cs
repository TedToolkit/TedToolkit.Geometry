using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class MappedExtrusionValidationTests
{
    private static readonly Vector3d Translation = new(.25, -.75, 2);
    private static readonly Bounds2d EllipseDomain = new(Radians(20), -.4, Radians(150), 2);
    private static readonly Ellipse3d Ellipse = new(Frame3d.Identity, 4, 1);

    /// <summary>Compares the representation report with native chart, knot, and point checks.</summary>
    [Test]
    [Arguments(0, false, LinearExtrusionGeometryIssues.None)]
    [Arguments(1, true, LinearExtrusionGeometryIssues.None)]
    [Arguments(2, false, LinearExtrusionGeometryIssues.None)]
    [Arguments(3, true, LinearExtrusionGeometryIssues.SplinePoint)]
    [Arguments(4, true, LinearExtrusionGeometryIssues.SplineGeneratorKnots)]
    [Arguments(5, true, LinearExtrusionGeometryIssues.None)]
    [Arguments(6, true, LinearExtrusionGeometryIssues.SplineGeneratorKnots | LinearExtrusionGeometryIssues.SplinePoint)]
    [Arguments(7, false, LinearExtrusionGeometryIssues.None)]
    public async Task Should_match_the_native_mapped_representation_report(int scenario, bool swapAxes, LinearExtrusionGeometryIssues expected)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-mapped-validation-{scenario}"];
        var domain = scenario switch
        {
            0 => new Bounds2d(0, -.4, Math.Tau, 2),
            7 => new Bounds2d(Radians(330), -.4, Radians(390), 2),
            _ => EllipseDomain,
        };
        ICurve3d profile = scenario is 0 or 7 ? new Circle3d(Frame3d.Identity, 2) : Ellipse;
        var extrusion = new LinearExtrusionSurface3d(profile, Translation);
        var form = extrusion.ToMappedSplineForm(domain, swapAxes);
        var candidate = scenario switch
        {
            2 => form.Spline.Transform(Transform3d.Identity.Translate(new(0, 0, .5e-6))),
            3 => form.Spline.Transform(Transform3d.Identity.Translate(new(0, 0, 2e-6))),
            4 => form.Spline.InsertKnotV(.42),
            5 => form.Spline.InsertKnotU(.3),
            6 => form.Spline.InsertKnotV(.42).Transform(Transform3d.Identity.Translate(new(0, 0, 2e-6))),
            _ => (BSplineSurface)SurfaceConverter.ToKernel(SurfaceConverter.ToRecord(form.Spline)),
        };
        var check = form.CheckParameterization(candidate);
        var nativeIssues = LinearExtrusionGeometryIssues.None;
        if (native[0] != 0)
            nativeIssues |= LinearExtrusionGeometryIssues.SplineGeneratorKnots;
        if (native[1] != 0)
            nativeIssues |= LinearExtrusionGeometryIssues.SplineParameterRoundTrip;
        if (native[2] != 0)
            nativeIssues |= LinearExtrusionGeometryIssues.SplinePoint;

        await Assert.That(nativeIssues).IsEqualTo(expected);
        await Assert.That(check.Issues).IsEqualTo(nativeIssues);
        await Assert.That(check.MaximumGap.HasValue).IsTrue();
        await Assert.That(check.MaximumGap.GetValueOrDefault()).IsEqualTo(native[3]).Within(3e-12);
        await Assert.That(check.AtAnalyticParameters.HasValue).IsTrue();
        var authored = check.AtAnalyticParameters.GetValueOrDefault();
        var uv = form.ToSplineParameters(authored);
        var gap = candidate.Evaluate(uv.X, uv.Y).OffsetFrom(extrusion.Evaluate(authored.X, authored.Y)).Length;
        await Assert.That(gap).IsEqualTo(check.MaximumGap.GetValueOrDefault()).Within(1e-14);
    }

    /// <summary>Checks that the greatest sampled gap is reported even when earlier stations pass the tolerance.</summary>
    [Test]
    public async Task Should_return_the_largest_gap_at_its_authored_station()
    {
        var extrusion = new LinearExtrusionSurface3d(Ellipse, Translation);
        var form = extrusion.ToMappedSplineForm(EllipseDomain);
        var spline = form.Spline;
        var points = spline.ControlPoints.ToArray();
        for (var index = 1; index < points.Length; index += 2)
            points[index] = points[index].Along(new(0, 0, 3e-6), 1);
        var edited = new BSplineSurface(spline.DegreeU, spline.DegreeV, points, spline.KnotsU, spline.KnotsV, spline.Weights);

        var check = form.CheckParameterization(edited);
        await Assert.That(check.Issues).IsEqualTo(LinearExtrusionGeometryIssues.SplinePoint);
        await Assert.That(check.MaximumGap.GetValueOrDefault()).IsEqualTo(3e-6).Within(1e-12);
        await Assert.That(check.AtAnalyticParameters.GetValueOrDefault().Y).IsEqualTo(EllipseDomain.Max.Y);
    }

    /// <summary>Checks that a different active coordinate rectangle leaves the point comparison unavailable.</summary>
    [Test]
    public async Task Should_report_a_chart_mismatch_without_a_sample_gap()
    {
        var form = new LinearExtrusionSurface3d(Ellipse, Translation).ToMappedSplineForm(EllipseDomain, swapAxes: true);
        var check = form.CheckParameterization(form.Spline.SwapUV());
        await Assert.That(check).IsEqualTo(new LinearExtrusionParameterizationCheck(LinearExtrusionGeometryIssues.SplineDomain));
        await Assert.That(() => form.CheckParameterization(cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Compares a restored hyperbolic spline in its nonlinear chart.</summary>
    [Test]
    public async Task Should_check_a_restored_hyperbolic_form_at_corresponding_parameters()
    {
        var native = (await CurvatureSampleReference.Read())["extrusion-hyperbolic-1"];
        var interval = new ParameterInterval(-.6, .9);
        var extrusion = new LinearExtrusionSurface3d(new Hyperbola3d(Frame3d.Identity, 1.3, .65, interval), new(0, 0, 1));
        var form = extrusion.ToMappedSplineForm(new(interval.Min, -.4, interval.Max, 2), swapAxes: true);
        var restored = (BSplineSurface)SurfaceConverter.ToKernel(SurfaceConverter.ToRecord(form.Spline));
        var check = form.CheckParameterization(restored);

        await Assert.That(native[2]).IsEqualTo(1);
        await Assert.That(check.Issues).IsEqualTo(LinearExtrusionGeometryIssues.None);
        await Assert.That(check.MaximumGap.GetValueOrDefault()).IsLessThan(2e-12);
    }

    /// <summary>Checks coordinate loss when a very wide rational span compresses an interior sample to an endpoint.</summary>
    [Test]
    public async Task Should_report_round_trip_loss_for_a_poorly_resolved_hyperbolic_chart()
    {
        var hyperbola = new Hyperbola3d(Frame3d.Identity, 1.3, .65, new(-120, 120));
        var form = new LinearExtrusionSurface3d(hyperbola, new(0, 0, 1)).ToMappedSplineForm(new(-120, 0, 120, 1));
        var check = form.CheckParameterization();
        await Assert.That(check.Issues).IsEqualTo(LinearExtrusionGeometryIssues.SplineParameterRoundTrip | LinearExtrusionGeometryIssues.SplinePoint);
        await Assert.That(check.MaximumGap.HasValue).IsTrue();
        await Assert.That(check.MaximumGap.GetValueOrDefault()).IsGreaterThan(1);
    }

    private static double Radians(double degrees) => degrees * (Math.PI / 180);
}
