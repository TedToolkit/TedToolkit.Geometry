namespace TedToolkit.Geometry.Tests;

internal sealed class CheckSurfaceGeometryTests
{
    /// <summary>Compares the six native surface tests on regular and defective natural patches.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    [Arguments(9)]
    public async Task Should_match_the_native_natural_surface_geometry_findings(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-surface-base-geometry-{scenario}"];
        var surface = MakeSurface(scenario);
        var expected = SplineSurfaceGeometryIssues.None;
        for (var i = 0; i < native.Length; i++)
            if (native[i] != 0)
                expected |= (SplineSurfaceGeometryIssues)(1 << i);

        await Assert.That(surface.CheckSurfaceGeometry()).IsEqualTo(expected);
        if (scenario >= 7)
        {
            await Assert.That(surface.IsClosed(SurfaceParameterAxis.U)).IsEqualTo(scenario == 9);
            await Assert.That(expected.HasFlag(SplineSurfaceGeometryIssues.OverlappingOpenBoundaries)).IsEqualTo(scenario != 9);
        }
    }

    /// <summary>Checks that the B-rep validates the natural spline beyond the modeled face boundary.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_check_a_natural_knot_at_the_boundary_of_a_trimmed_face(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-spline-surface-base-geometry-{scenario}"];
        var planar = BrepFaceLoopValidationTests.MakeFace(12);
        var spline = new BSplineSurface(1, 1, [default, new(0, 10, 0), new(10, 0, 0), new(10, 10, 0),
            new(12, 0, scenario), new(12, 10, scenario)], [0, 0, 10, 12, 12], [0, 0, 10, 10]);
        var face = new BrepFace(spline, [new(0)], firstSideIsReversed: false, modeledDomain: new(0, 0, 10, 10));
        var body = new Brep(planar.Vertices.ToArray(), planar.Edges.ToArray(), planar.Loops.ToArray(), [face],
            planar.Shells.ToArray(), planar.Regions.ToArray(), planar.Tolerance);

        var report = body.CheckBrep();

        await Assert.That(report.GeometryChecked).IsEqualTo(native[0] != 0);
        await Assert.That(report.IsValid).IsEqualTo(native[1] != 0).Because(string.Join(", ", report.Findings));
        await Assert.That(report.Findings.Any(finding => finding is
            { Kind: BrepValidationKind.SplineSurfaceGeometry, Severity: BrepValidationSeverity.Failure, Index: 0 }))
            .IsEqualTo(native[2] != 0);
        await Assert.That(face.Surface.CheckSurfaceGeometry()).IsEqualTo(SplineSurfaceGeometryIssues.None);
    }

    /// <summary>Checks the supplied zone and cancellation for the surface geometry query.</summary>
    [Test]
    public async Task Should_apply_the_surface_zone_to_approximate_poles()
    {
        var surface = MakeSurface(6);
        await Assert.That(surface.CheckSurfaceGeometry(zoneTolerance: 1e-5)
            .HasFlag(SplineSurfaceGeometryIssues.ApproximatePole)).IsTrue();
        await Assert.That(surface.CheckSurfaceGeometry(zoneTolerance: 1e-6)
            .HasFlag(SplineSurfaceGeometryIssues.ApproximatePole)).IsFalse();
        await Assert.That(() => surface.CheckSurfaceGeometry(-1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.CheckSurfaceGeometry(cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static BSplineSurface MakeSurface(int scenario)
    {
        Point3d[] points = scenario switch
        {
            1 => [default, new(1, .005, 0), new(1, 0, 0), new(1, 2, .2)],
            2 => [default, default, default, default],
            3 => [default, default, new(1, 0, 0), new(1, 0, 0)],
            4 => [default, new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
            5 => [default, default, new(1, 0, 0), new(1, 1, 0)],
            6 => [default, new(0, 2e-6, 0), new(1, 0, 0), new(1, 1, 0)],
            7 => [default, new(2, 0, 0), new(0, 1, 0), new(2, 1, 0), new(1, 0, 0), new(3, 0, 0)],
            8 => [new(1, 0, 0), new(1, 1, 0), new(1, 0, 1), new(1, 1, 1),
                new(1, 0, -1), new(1, 1, -1), new(1, 0, 0), new(1, 1, 0)],
            9 => [new(1, 0, 0), new(1, 1, 0), new(2, 0, 1), new(2, 1, 1),
                new(2, 0, -1), new(2, 1, -1), new(1, 0, 0), new(1, 1, 0)],
            _ => [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
        };
        double[] u = scenario switch
        {
            4 => [0, 0, .5, 1, 1],
            7 => [0, 0, 0, 1, 1, 1],
            8 or 9 => [0, 0, 0, 0, 1, 1, 1, 1],
            _ => [0, 0, 1, 1],
        };
        return new(scenario == 7 ? 2 : scenario >= 8 ? 3 : 1, 1, points, u, [0, 0, 1, 1]);
    }
}
