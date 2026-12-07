namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSilhouetteTests
{
    private const double Degrees = Math.PI / 180;
    private static readonly Bounds2d RadialDomain = new(0, 0, Math.Tau, 5);
    private static readonly Bounds2d SphereBand = new(0, -70 * Degrees, Math.Tau, 70 * Degrees);

    [Test]
    [Arguments("sphere-parallel")]
    [Arguments("sphere-eye")]
    [Arguments("sphere-band")]
    [Arguments("cylinder-parallel")]
    [Arguments("cylinder-eye")]
    [Arguments("cone-parallel")]
    [Arguments("cone-eye")]
    public async Task Should_cover_native_spatial_traces_and_their_lifted_parameter_curves(string name)
    {
        var native = await SolidCoreReference.ReadObservations("surface_silhouette", "TEDTOOLKIT_SURFACE_SILHOUETTE_REFERENCE");
        var (surface, domain, parallel, eye) = ReadCase(name);
        var projection = eye is Point3d origin ? PlaneProjection3d.Perspective(default, default, origin) :
            PlaneProjection3d.Parallel(default, parallel);
        await Assert.That(SurfaceIntersections.TryGetSilhouetteCurves(surface, domain, projection, out var segments)).IsTrue();

        var row = native[name];
        await Assert.That(row.Length).IsEqualTo(1 + (int)row[0] * 5 * 6);
        await Assert.That(segments.Length).IsGreaterThan(0);
        if (surface is SphereSurface3d && name != "sphere-band")
            await Assert.That(segments.Sum(part => part.Curve.DomainEnd - part.Curve.DomainStart)).IsEqualTo(Math.Tau).Within(1e-12);
        if (surface is CylinderSurface3d or ConeSurface3d)
            await Assert.That(segments.Length).IsEqualTo((int)row[0]);
        for (var index = 1; index < row.Length; index += 6)
        {
            var xyz = new Point3d(row[index], row[index + 1], row[index + 2]);
            var fromUv = new Point3d(row[index + 3], row[index + 4], row[index + 5]);
            await Assert.That(ClosestDistance(xyz, segments)).IsLessThan(2e-6);
            await Assert.That(ClosestDistance(fromUv, segments)).IsLessThan(2e-6);
        }
        await CheckPairedCurves(surface, domain, segments, parallel, eye);
    }

    [Test]
    public async Task Should_split_at_a_pole_and_keep_both_one_sided_uv_limits()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 2);
        var domain = new Bounds2d(-Math.PI, -Math.PI / 2, Math.PI, Math.PI / 2);
        var view = new Vector3d(1, 0, 0);
        var projection = PlaneProjection3d.Parallel(default, view);
        await Assert.That(SurfaceIntersections.TryGetSilhouetteCurves(sphere, domain, projection, out var segments)).IsTrue();
        await Assert.That(segments.Length).IsEqualTo(2);
        await CheckPairedCurves(sphere, domain, segments, view, null);
        foreach (var segment in segments)
        {
            var start = segment.Parameters.Evaluate(segment.Curve.DomainStart);
            var end = segment.Parameters.Evaluate(segment.Curve.DomainEnd);
            await Assert.That(Math.Abs(start.X)).IsEqualTo(Math.PI / 2).Within(1e-12);
            await Assert.That(start.X).IsEqualTo(end.X).Within(1e-12);
            await Assert.That(start.Y).IsEqualTo(-end.Y).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_clip_a_ruling_to_a_shifted_chart_and_keep_it_once_at_the_seam()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 2, Math.Atan(.5));
        var domain = new Bounds2d(Math.Tau, 1, Math.Tau + .1, 3);
        var eye = new Point3d(5, 2, 6);
        var projection = PlaneProjection3d.Perspective(default, default, eye);
        await Assert.That(SurfaceIntersections.TryGetSilhouetteCurves(cone, domain, projection, out var segments)).IsTrue();
        await Assert.That(segments.Length).IsEqualTo(1);
        await CheckPairedCurves(cone, domain, segments, default, eye);
        var curve = segments.Single().Parameters;
        await Assert.That(curve.Evaluate(curve.DomainStart)).IsEqualTo(new Point2d(Math.Tau, 1));
        await Assert.That(curve.Evaluate(curve.DomainEnd)).IsEqualTo(new Point2d(Math.Tau, 3));
    }

    [Test]
    public async Task Should_preserve_the_surface_chart_under_a_rigid_placement()
    {
        var frame = Frame3d.FromEulerAngles(.4, -.6, .3, new(3, -4, 1));
        var domain = new Bounds2d(Math.PI / 3, -1.2, Math.PI / 3 + Math.Tau, 1.4);
        var sphere = new SphereSurface3d(frame, 2);
        var eye = frame.ToWorld(new Point3d(1, 1, 6));
        var projection = PlaneProjection3d.Perspective(default, default, eye);
        await Assert.That(SurfaceIntersections.TryGetSilhouetteCurves(sphere, domain, projection, out var branches)).IsTrue();
        await Assert.That(branches.Sum(part => part.Curve.DomainEnd - part.Curve.DomainStart)).IsEqualTo(Math.Tau).Within(1e-12);
        await CheckPairedCurves(sphere, domain, branches, default, eye);
    }

    [Test]
    public async Task Should_split_a_cone_ruling_at_the_apex_on_a_signed_radius_chart()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 2, -Math.Atan(.5));
        var domain = new Bounds2d(0, 0, Math.Tau, 8);
        var view = new Vector3d(2, 1, 1);
        var projection = PlaneProjection3d.Parallel(default, view);
        await Assert.That(SurfaceIntersections.TryGetSilhouetteCurves(cone, domain, projection, out var branches)).IsTrue();
        await Assert.That(branches.Length).IsEqualTo(4);
        await CheckPairedCurves(cone, domain, branches, view, null);
        foreach (var part in branches)
        {
            var min = part.Parameters.Evaluate(part.Curve.DomainStart).Y;
            var max = part.Parameters.Evaluate(part.Curve.DomainEnd).Y;
            await Assert.That(Math.Min(Math.Abs(min - 4), Math.Abs(max - 4))).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_handle_a_view_with_no_regular_branch_and_cancel()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 2);
        var eye = PlaneProjection3d.Perspective(default, default, new(0, .5, 0));
        await Assert.That(SurfaceIntersections.TryGetSilhouetteCurves(sphere, SphereBand, eye, out var segments)).IsTrue();
        await Assert.That(segments.Length).IsEqualTo(0);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        var axial = PlaneProjection3d.Parallel(default, new(0, 0, 1));
        await Assert.That(SurfaceIntersections.TryGetSilhouetteCurves(cylinder, RadialDomain, axial, out segments)).IsTrue();
        await Assert.That(segments.Length).IsEqualTo(0);
        await Assert.That(SurfaceIntersections.TryGetSilhouetteCurves(cylinder, Bounds2d.Empty, axial, out _)).IsFalse();
        await Assert.That(() => SurfaceIntersections.TryGetSilhouetteCurves(sphere, SphereBand, eye, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static (ISurface3d Surface, Bounds2d Domain, Vector3d Parallel, Point3d? Eye) ReadCase(string name) => name switch
    {
        "sphere-parallel" => (new SphereSurface3d(Frame3d.Identity, 2), SphereBand, new(.6, 0, .8), null),
        "sphere-eye" => (new SphereSurface3d(Frame3d.Identity, 2), SphereBand, default, new(1, 1, 6)),
        "sphere-band" => (new SphereSurface3d(Frame3d.Identity, 2), new(30 * Degrees, -20 * Degrees, 240 * Degrees, 40 * Degrees),
            new(.6, 0, .8), null),
        "cylinder-parallel" => (new CylinderSurface3d(Frame3d.Identity, 2), RadialDomain, new(2, 1, 1), null),
        "cylinder-eye" => (new CylinderSurface3d(Frame3d.Identity, 2), RadialDomain, default, new(5, 2, 6)),
        "cone-parallel" => (new ConeSurface3d(Frame3d.Identity, 2, Math.Atan(.5)), RadialDomain, new(2, 1, 1), null),
        _ => (new ConeSurface3d(Frame3d.Identity, 2, Math.Atan(.5)), RadialDomain, default, new(5, 2, 6)),
    };

    private static async Task CheckPairedCurves(ISurface3d surface, Bounds2d domain, SurfaceSilhouetteSegment[] branches,
        Vector3d parallel, Point3d? eye)
    {
        foreach (var part in branches)
        {
            await Assert.That(part.Curve.DomainStart).IsEqualTo(part.Parameters.DomainStart);
            await Assert.That(part.Curve.DomainEnd).IsEqualTo(part.Parameters.DomainEnd);
            for (var index = 0; index <= 16; index++)
            {
                var t = double.Lerp(part.Curve.DomainStart, part.Curve.DomainEnd, index / 16d);
                var (uv, velocity) = part.Parameters.EvaluateWithDerivative(t);
                await Assert.That(domain.Contains(uv)).IsTrue();
                var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
                var jet = part.Curve.EvaluateJet(t, SplineKnotSide.Right);
                await Assert.That(point.OffsetFrom(jet.Position).Length).IsLessThan(2e-11);
                var viewedFrom = eye is Point3d origin ? origin.OffsetFrom(point) : parallel;
                var normal = du.Cross(dv);
                if (normal.Length > 1e-10)
                    await Assert.That(Math.Abs(normal.Dot(viewedFrom) / normal.Length / viewedFrom.Length)).IsLessThan(2e-11);
                var tangent = du.Scale(velocity.X).Add(dv.Scale(velocity.Y));
                await Assert.That(tangent.Subtract(jet.FirstDerivative).Length).IsLessThan(2e-10);
            }
        }
    }

    private static double ClosestDistance(Point3d point, SurfaceSilhouetteSegment[] segments) =>
        segments.Min(part => part.Curve switch
        {
            CircularArc3d arc => arc.ClosestPointTo(point).Distance,
            LineSegment3d line => line.ClosestPointTo(point).Distance,
            _ => throw new InvalidOperationException("Unexpected analytic silhouette type."),
        });
}
