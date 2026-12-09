namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceSurfaceValidationTests
{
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
    [Arguments(10)]
    [Arguments(11)]
    public async Task Should_match_native_face_rectangle_and_support_checks(int scenario)
    {
        var reference = (await CurvatureSampleReference.Read())["brep-face-support-validation"];
        var body = MakeFace(scenario);
        Bounds2d? domain = scenario switch
        {
            1 => new(2, 2, 8, 9),
            2 => new(-0.001, 0, 10, 10),
            3 => new(-0.5e-12, 0, 10, 10),
            4 => new(0, 0, 0.5e-12, 10),
            5 => new(0, 0, 0, 0),
            10 => new(.1, .1, 9.9, 9.9),
            _ => null,
        };
        var issues = body.CheckFaceSurface(new(0), domain);
        var offset = 4 * scenario;
        await Assert.That(issues.HasFlag(BrepFaceSurfaceIssues.OutsideNaturalDomain)).IsEqualTo(reference[offset] != 0);
        await Assert.That(issues.HasFlag(BrepFaceSurfaceIssues.InvalidParameterSpan)).IsEqualTo(reference[offset + 1] != 0);
        await Assert.That(issues.HasFlag(BrepFaceSurfaceIssues.PointSized)).IsEqualTo(reference[offset + 2] != 0);
        await Assert.That(issues.HasFlag(BrepFaceSurfaceIssues.CurveSized)).IsEqualTo(reference[offset + 3] != 0);
        await Assert.That(issues.HasFlag(BrepFaceSurfaceIssues.Unmeasured)).IsFalse();
    }

    [Test]
    public async Task Should_check_the_modeled_rectangle_on_the_original_spline()
    {
        var body = MakeFace(9, new(.1, .1, 9.9, 9.9));
        var trimmed = body.CheckFaceSurface(new(0));
        await Assert.That(trimmed).IsEqualTo(BrepFaceSurfaceIssues.CurveSized);
        var full = body.CheckFaceSurface(new(0), new(0, 0, 10, 10));
        await Assert.That(full).IsEqualTo(BrepFaceSurfaceIssues.PointSized | BrepFaceSurfaceIssues.CurveSized);
    }

    [Test]
    [Arguments(0d, 1e-7, false)]
    [Arguments(1e-2, 1e-7, true)]
    [Arguments(0d, 1e-2, true)]
    [Arguments(1e-7, 1e-2, false)]
    public async Task Should_use_authored_face_tolerance_with_body_fallback(double faceTolerance, double bodyTolerance,
        bool degenerates)
    {
        var body = MakeFace(12, faceTolerance: faceTolerance, bodyTolerance: bodyTolerance);
        var expected = degenerates
            ? BrepFaceSurfaceIssues.PointSized | BrepFaceSurfaceIssues.CurveSized
            : BrepFaceSurfaceIssues.None;

        await Assert.That(body.CheckFaceSurface(new(0))).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_reject_degenerate_solid_support_before_geometric_gaps_and_volume()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var faces = body.Faces.ToArray();
        var original = faces[0];
        var domain = original.NurbsForm.ActiveSurfaceBounds;
        var replacement = new BSplineSurface(1, 1, [default, default, default, default],
            [domain.Min.X, domain.Min.X, domain.Max.X, domain.Max.X],
            [domain.Min.Y, domain.Min.Y, domain.Max.Y, domain.Max.Y]);
        faces[0] = new(replacement, original.Loops.ToArray(), original.FirstSideIsReversed);
        var invalid = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);

        var result = invalid.CheckOutwardSolid();
        await Assert.That(result.Status).IsEqualTo(BrepSolidCheckStatus.InvalidFaceSurface);
        await Assert.That(result.FaceSurfaceIssue).IsEqualTo((new BrepFaceId(0),
            BrepFaceSurfaceIssues.PointSized | BrepFaceSurfaceIssues.CurveSized));
        await Assert.That(result.Gaps).IsNull();
        await Assert.That(result.Volume).IsNull();
    }

    [Test]
    public async Task Should_observe_cancellation_and_reject_an_unknown_face()
    {
        var body = MakeFace(0);
        using var source = new CancellationTokenSource();
        source.Cancel();
        await Assert.That(() => body.CheckFaceSurface(new(0), cancellationToken: source.Token)).Throws<OperationCanceledException>();
        await Assert.That(() => body.CheckFaceSurface(new(1))).Throws<ArgumentOutOfRangeException>();
    }

    private static Brep MakeFace(int scenario, Bounds2d? domain = null, double faceTolerance = 0,
        double bodyTolerance = 1e-7)
    {
        Point3d[] controls = scenario switch
        {
            6 => [default, default, default, default],
            7 => [default, default, new(10, 0, 0), new(10, 0, 0)],
            8 => [default, new(10, 1e-6, 0), new(10, 0, 0), new(20, 1e-6, 0)],
            9 or 10 => [default, new(0, 2e-8, 0), new(2e-8, 0, 0), new(2e-8, 2e-8, 0)],
            11 => [new(1e10, 0, 0), new(1e10, 2, 0), new(1e10 + 2, 0, 0), new(1e10 + 2, 2, 0)],
            12 => [default, new(0, .001, 0), new(.001, 0, 0), new(.001, .001, 0)],
            _ => [default, new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)],
        };
        double[] knots = [0, 0, 10, 10];
        var form = new BSplineSurface(1, 1, controls, knots, knots, scenario is 9 or 10 ? [1, .8, .8, 1] : []);
        var face = new BrepFace(form, [], false, modeledDomain: domain).WithTolerance(faceTolerance);
        return new([], [], [], [face], [], [new(true, [])], bodyTolerance);
    }
}
