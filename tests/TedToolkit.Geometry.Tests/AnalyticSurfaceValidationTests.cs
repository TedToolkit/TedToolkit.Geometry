using static TedToolkit.Geometry.AnalyticSurfaceGeometryIssues;

namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticSurfaceValidationTests
{
    /// <summary>Compares angular width and absolute endpoint limits on a bounded cylinder.</summary>
    [Test]
    [Arguments(0, 0, 360)]
    [Arguments(1, 350, 400)]
    [Arguments(2, -400, -20)]
    [Arguments(3, 0, 360.00005)]
    [Arguments(4, 0, 360.0002)]
    public async Task Should_check_cylinder_sweep_width_and_endpoints(int scenario, double start, double end)
    {
        var native = (await CurvatureSampleReference.Read())[$"analytic-surface-geometry-cylinder-{scenario}"];
        var chart = new AnalyticFaceChart(new CylinderFaceLabel(Frame3d.Identity, 2), new(Radians(start), 0, Radians(end), 3));
        var expected = Include(native[0], SweepTooWide) | Include(native[1], CylinderSweepOutsideTurn);
        await Assert.That(chart.CheckGeometry()).IsEqualTo(expected);
    }

    /// <summary>Compares both cone radii and the placement of the axial apex.</summary>
    [Test]
    [Arguments(0, 2, 1)]
    [Arguments(1, 2, 0)]
    [Arguments(2, 2, -1)]
    [Arguments(3, -1, 2)]
    [Arguments(4, -2, -1)]
    public async Task Should_distinguish_a_boundary_apex_from_an_interior_apex(int scenario, double bottom, double top)
    {
        var native = (await CurvatureSampleReference.Read())[$"analytic-surface-geometry-cone-{scenario}"];
        var chart = new AnalyticFaceChart(new ConeFaceLabel(Frame3d.Identity, bottom, Math.Atan2(top - bottom, 3)),
            new(0, 0, Math.Tau, 3));
        var expected = Include(native[0], NegativeConeEndRadius) | Include(native[1], InteriorConeApex);
        await Assert.That(chart.CheckGeometry()).IsEqualTo(expected);
    }

    /// <summary>Compares both angular spans and the position of each spherical pole.</summary>
    [Test]
    [Arguments(0, 360, -90, 90)]
    [Arguments(1, 360, -100, 80)]
    [Arguments(2, 360, 0, 100)]
    [Arguments(3, 360, -95, 95)]
    [Arguments(4, 400, -90, 90)]
    [Arguments(5, 360, -90.00005, 90)]
    public async Task Should_check_sphere_width_and_both_meridian_poles(int scenario, double end, double south, double north)
    {
        var native = (await CurvatureSampleReference.Read())[$"analytic-surface-geometry-sphere-{scenario}"];
        var chart = new AnalyticFaceChart(new SphereFaceLabel(Frame3d.Identity, 2), new(0, Radians(south), Radians(end), Radians(north)));
        await Assert.That(native[4] != 0).IsEqualTo(scenario == 4);
        if (native[4] != 0)
        {
            await Assert.That(chart.CheckGeometry()).IsEqualTo(SweepTooWide);
            return;
        }
        var expected = Include(native[0], SweepTooWide) | Include(native[1], MeridianTooWide) |
            Include(native[2], NegativeMeridianPoleInside) | Include(native[3], PositiveMeridianPoleInside);
        await Assert.That(chart.CheckGeometry()).IsEqualTo(expected);
    }

    /// <summary>Compares ring, horn, and spindle torus bounds, including a shifted tube origin.</summary>
    [Test]
    [Arguments(0, 5, 1, 0, 360, 0)]
    [Arguments(1, 5, 1, 0, 400, 0)]
    [Arguments(2, 1, 2, 0, 360, 0)]
    [Arguments(3, 1, 2, -120, 120, 0)]
    [Arguments(4, 1, 2, -135, -105, 0)]
    [Arguments(5, 1, 2, 15, 45, 90)]
    [Arguments(6, 2, 2, 0, 360, 0)]
    [Arguments(7, -1, 2, 0, 30, 0)]
    public async Task Should_check_torus_tube_width_and_spindle_apexes(int scenario, double major, double minor,
        double start, double end, double phase)
    {
        var native = (await CurvatureSampleReference.Read())[$"analytic-surface-geometry-torus-{scenario}"];
        var chart = new AnalyticFaceChart(new TorusFaceLabel(Frame3d.Identity, major, minor, Radians(phase)),
            new(0, Radians(start), Math.Tau, Radians(end)));
        var report = chart.CheckGeometry();
        var expected = Include(native[0], InvalidRadius) | Include(native[1], InvalidTubeRadius) |
            Include(native[2], SweepTooWide) | Include(native[3], MeridianTooWide);
        const AnalyticSurfaceGeometryIssues poles = NegativeMeridianPoleInside | PositiveMeridianPoleInside;
        await Assert.That(report & ~poles).IsEqualTo(expected);
        // SolidCore reports both apexes under the same test identity.
        await Assert.That((report & poles) != None).IsEqualTo(native[4] != 0);
        if (scenario == 2)
            await Assert.That(report & poles).IsEqualTo(poles);
        if (scenario is 4 or 5)
            await Assert.That(report).IsEqualTo(scenario == 4 ? NegativeMeridianPoleInside : PositiveMeridianPoleInside);
    }

    /// <summary>Checks the angular direction of a placed revolution with its profile on U.</summary>
    [Test]
    public async Task Should_read_the_angular_axis_of_a_profile_first_revolution()
    {
        var profile = new LineSegment3d(new(1, 0, 0), new(1, 0, 2));
        var label = new RevolutionFaceLabel(new(profile, default, new(0, 0, 1), Transform3d.Identity, profileParameterFirst: true));
        await Assert.That(new AnalyticFaceChart(label, new(0, 0, 10, Math.PI)).CheckGeometry()).IsEqualTo(None);
        await Assert.That(new AnalyticFaceChart(label, new(0, 0, 1, Math.Tau + .01)).CheckGeometry()).IsEqualTo(SweepTooWide);
        await Assert.That(new AnalyticFaceChart(label, default).CheckGeometry()).IsEqualTo(InvalidDomain);
    }

    /// <summary>Checks that a whole-body report retains evidence of an invalid analytic label.</summary>
    [Test]
    public async Task Should_report_an_invalid_cylinder_definition_on_its_face()
    {
        var source = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3);
        var faces = source.Faces.ToArray();
        var index = Array.FindIndex(faces, static face => face.SurfaceLabel is CylinderFaceLabel);
        var label = (CylinderFaceLabel)faces[index].SurfaceLabel!;
        faces[index] = faces[index].WithSurfaceLabel(label with { Radius = 0 });
        var body = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(),
            faces, source.Shells.ToArray(), source.Regions.ToArray(), source.Tolerance);

        var result = body.CheckBrep();

        await Assert.That(result.GeometryChecked).IsTrue();
        await Assert.That(result.IsValid).IsFalse();
        await Assert.That(result.Findings.Single(finding => finding.Kind == BrepValidationKind.AnalyticSurfaceDefinition))
            .IsEqualTo(new BrepValidationFinding(BrepValidationKind.AnalyticSurfaceDefinition, BrepValidationSeverity.Failure,
                BrepTopologyEntity.Face, index));
        await Assert.That(source.CheckBrep().Findings.Any(finding => finding.Kind == BrepValidationKind.AnalyticSurfaceDefinition))
            .IsFalse();
    }

    private static double Radians(double degrees) => degrees * (Math.PI / 180);

    private static AnalyticSurfaceGeometryIssues Include(double value, AnalyticSurfaceGeometryIssues issue) =>
        value == 0 ? None : issue;
}
