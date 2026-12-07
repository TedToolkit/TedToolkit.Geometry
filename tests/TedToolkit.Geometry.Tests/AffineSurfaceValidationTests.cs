namespace TedToolkit.Geometry.Tests;

internal sealed class AffineSurfaceValidationTests
{
    /// <summary>Compares raw placement checks independently of the frame factory's normalization.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    public async Task Should_match_the_native_frame_axis_tolerance(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"frame-axis-validation-{scenario}"];
        Vector3d x = new(1, 0, 0);
        Vector3d y = new(0, 1, 0);
        (Vector3d first, Vector3d second) = scenario switch
        {
            1 => (x, new Vector3d(.01, 1, 0)),
            2 => (new Vector3d(2, 0, 0), new(0, .5, 0)),
            3 => (default, default),
            4 => (new(1 + 2e-13, 0, 0), y),
            5 => (new(1 + 1e-12, 0, 0), y),
            6 => (y, x),
            _ => (x, y),
        };
        var expected = (FrameAxisIssues)((int)native[0] + 2 * (int)native[1] + 4 * (int)native[2]);
        await Assert.That(Frame3d.CheckAxes(first, second)).IsEqualTo(expected);
        if (Frame3d.TryCreate(default, first, second, out var canonical))
            await Assert.That(canonical.CheckAxes()).IsEqualTo(FrameAxisIssues.None);
    }

    /// <summary>Compares the affine rectangle, scale, and corresponding diagonal spline corners.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    public async Task Should_match_native_plane_range_and_corner_findings(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"plane-surface-validation-{scenario}"];
        PlanarSurface3d plane = scenario switch
        {
            1 => new PlanarSurface3d(new(10, -3, 4), new(0, 2, 0), new(0, 0, .5)),
            4 => new(default, new(2.5e-13, 0, 0), new(0, 1, 0)),
            5 => new(default, new(1, 0, 0), new(0, 2.5e-13, 0)),
            _ => new(default, new(1, 0, 0), new(0, 1, 0)),
        };
        var domain = new Bounds2d(0, 0, scenario == 2 ? 0 : 2, scenario == 3 ? 0 : 3);
        var spline = scenario switch
        {
            0 or 1 => plane.CreatePatch(domain),
            6 => plane.CreatePatch(domain).Transform(Transform3d.Identity.Translate(new(0, 0, .001))),
            7 => plane.CreatePatch(new(0, 0, 1, 3)),
            _ => null,
        };
        var expected = PlanarSurfaceGeometryIssues.None;
        for (var i = 0; i < native.Length; i++)
            if (native[i] != 0)
                expected |= (PlanarSurfaceGeometryIssues)(1 << i);

        await Assert.That(plane.CheckGeometry(domain, spline)).IsEqualTo(expected);
    }

    /// <summary>Checks a skew plane and dispatch of the affine scale check in a whole-body report.</summary>
    [Test]
    public async Task Should_keep_affine_axis_lengths_and_allow_skew_coordinates()
    {
        var skewed = new PlanarSurface3d(default, new(2, 0, 0), new(1, 2, 0));
        var domain = new Bounds2d(-1, -2, 2, 3);
        await Assert.That(skewed.CheckGeometry(domain, skewed.CreatePatch(domain))).IsEqualTo(PlanarSurfaceGeometryIssues.None);

        var smallScale = new PlanarSurface3d(default, new(5e-13, 0, 0), new(0, 1, 0));
        var body = BrepPrimitives.CreatePlanarRectangle(smallScale, new(0, 0, 1e13, 3));
        var report = body.CheckBrep();
        await Assert.That(report.GeometryChecked).IsTrue();
        await Assert.That(report.Findings.Single(finding => finding.Kind == BrepValidationKind.PlanarSurfaceGeometry))
            .IsEqualTo(new BrepValidationFinding(BrepValidationKind.PlanarSurfaceGeometry, BrepValidationSeverity.Failure,
                BrepTopologyEntity.Face, 0));
    }

    /// <summary>Compares extrusion extents, singular line sweeps, and the representation tolerance.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    public async Task Should_match_native_linear_extrusion_findings(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"linear-extrusion-validation-{scenario}"];
        var line = new LineSegment3d(default, new(2, 0, 0));
        Vector3d direction = scenario switch
        {
            2 => new(0, 0, 4e-13),
            3 => new(1, 0, 0),
            4 => new(-1, 0, 0),
            _ => new(0, 0, 1),
        };
        var extrusion = new LinearExtrusionSurface3d(line, direction);
        var domain = new Bounds2d(0, 0, 1, scenario == 1 ? 0 : 2);
        var spline = scenario is 0 or 5 or 6 ? extrusion.ToSplineForm(domain) : null;
        if (scenario >= 5)
            spline = spline!.Transform(Transform3d.Identity.Translate(new(0, scenario == 5 ? .5e-6 : 2e-6, 0)));
        LinearExtrusionGeometryIssues[] flags = [LinearExtrusionGeometryIssues.SweepVector, LinearExtrusionGeometryIssues.InvalidURange,
            LinearExtrusionGeometryIssues.InvalidVRange, LinearExtrusionGeometryIssues.SingularLineSweep, LinearExtrusionGeometryIssues.SplinePoint];
        var expected = LinearExtrusionGeometryIssues.None;
        for (var i = 0; i < native.Length; i++)
            if (native[i] != 0)
                expected |= flags[i];
        await Assert.That(extrusion.CheckGeometry(domain, spline)).IsEqualTo(expected);
    }

    /// <summary>Checks that bounded subintervals of the profile preserve the original parameterization.</summary>
    [Test]
    public async Task Should_allow_profile_subintervals_and_report_mismatched_spline_domains()
    {
        var profile = new BSplineCurve(2, [default, new(1, 1, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var extrusion = new LinearExtrusionSurface3d(profile, new(0, 0, 1));
        var domain = new Bounds2d(.2, -.3, .8, 1.2);
        var spline = extrusion.ToSplineForm(domain);
        await Assert.That(extrusion.CheckGeometry(domain, spline)).IsEqualTo(LinearExtrusionGeometryIssues.None);
        await Assert.That(extrusion.CheckGeometry(new(-.2, -.3, .8, 1.2))).IsEqualTo(LinearExtrusionGeometryIssues.OutsideProfile);
        await Assert.That(extrusion.CheckGeometry(domain, spline.Reparameterize(new(0, 0, 1, 1))))
            .IsEqualTo(LinearExtrusionGeometryIssues.SplineDomain);
        await Assert.That(() => extrusion.CheckGeometry(domain, spline, new(true))).Throws<OperationCanceledException>();
    }
}
