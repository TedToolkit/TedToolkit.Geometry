namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedAnalyticSurfaceExtensionTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Frame3d ConeFrame = Frame3d.Identity.Translate(new(1, -2, .5));
    private static readonly Bounds2d RadialDomain = new(0, 0, Math.PI / 2, 3);
    private static readonly Bounds2d SphereDomain = new(0, -Math.PI / 6, Math.PI / 2, Math.PI / 6);
    private static readonly Bounds2d TorusDomain = new(0, 0, Math.PI / 2, Math.PI / 2);
    private static readonly PlanarSurface3d Plane = new(default, new(2, 0, 0), new(0, .5, 0));
    private static readonly CylinderSurface3d Cylinder = new(ConeFrame, 2);
    private static readonly ConeSurface3d Cone = new(ConeFrame, 2, Math.Atan(-1d / 3));
    private static readonly SphereSurface3d Sphere = new(Frame3d.Identity.Translate(new(0, 0, 1)), 2);
    private static readonly TorusSurface3d Torus = new(default, 5, 1);

    [Test]
    [Arguments("scaled-plane-high", 3d)]
    [Arguments("scaled-plane-low", 1d)]
    [Arguments("plane-trimmed", 2d)]
    [Arguments("cylinder-sweep", .8)]
    [Arguments("cylinder-height", .5)]
    [Arguments("cone-slant", 1.2)]
    [Arguments("sphere-sweep", 1d)]
    [Arguments("sphere-pole", 2 * Math.PI / 3)]
    [Arguments("torus-sweep", 1d)]
    [Arguments("torus-tube", Math.PI / 2)]
    public async Task Should_widen_the_original_analytic_chart_like_solidcore(string name, double distance)
    {
        var expected = (await Native())[name];
        var (surface, domain, side, mode) = CreateCase(name);
        var result = surface.ExtendBoundaryByCertifiedDistance(domain, distance, side, mode);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(ReferenceEquals(surface, result.Surface)).IsTrue();
        await Assert.That(result.SourceDomain).IsEqualTo(domain);
        await Assert.That(result.LengthMeasuredOnBasis).IsFalse();
        await Assert.That(result.MaximumSourceError).IsEqualTo(0);
        await Assert.That(result.MaximumConstructionError).IsEqualTo(0);
        var grown = result.Domain;
        await Assert.That(grown.Min.X).IsEqualTo(expected[0]).Within(2e-12);
        await Assert.That(grown.Min.Y).IsEqualTo(expected[1]).Within(2e-12);
        await Assert.That(grown.Max.X).IsEqualTo(expected[2]).Within(2e-12);
        await Assert.That(grown.Max.Y).IsEqualTo(expected[3]).Within(2e-12);
        await CheckLength(result.Length!.Value, distance, expected[4], expected[5]);
        var tip = SideMiddle(grown, side);
        var value = result.Surface!.Evaluate(tip.X, tip.Y);
        await Assert.That(value.OffsetFrom(new(expected[6], expected[7], expected[8])).Length).IsLessThan(1e-11);
    }

    [Test]
    [Arguments("past-pole", 3d, CertifiedSurfaceExtensionStatus.PastPole)]
    [Arguments("past-apex", 4d, CertifiedSurfaceExtensionStatus.PastApex)]
    [Arguments("over-turn", 20d, CertifiedSurfaceExtensionStatus.OverOneTurn)]
    public async Task Should_report_a_retryable_limit_on_an_analytic_boundary(string name, double distance,
        CertifiedSurfaceExtensionStatus status)
    {
        var expected = (await Native())[name][0];
        var (surface, domain, side, _) = CreateCase(name);
        var refused = surface.ExtendBoundaryByCertifiedDistance(domain, distance, side);
        await Assert.That(refused.Status).IsEqualTo(status);
        await Assert.That(refused.Surface).IsNull();
        await Assert.That(refused.Domain).IsEqualTo(domain);
        var reachable = refused.WorkableDistance!.Value;
        await Assert.That(reachable).IsEqualTo(expected).Within(2e-11);
        var grown = surface.ExtendBoundaryByCertifiedDistance(domain, reachable, side);
        await Assert.That(grown.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
    }

    [Test]
    [Arguments("cylinder-tangent", .7)]
    [Arguments("offset-high", 1d)]
    [Arguments("offset-low", 1d)]
    [Arguments("offset-height", 1d)]
    public async Task Should_extend_in_the_exact_spline_form_or_on_the_offset_basis(string name, double distance)
    {
        var expected = (await Native())[name];
        var (surface, domain, side, mode) = CreateCase(name);
        var result = surface.ExtendBoundaryByCertifiedDistance(domain, distance, side, mode);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await CheckLength(result.Length!.Value, distance, expected[0], expected[1]);
        if (surface is OffsetSurface3d offset)
        {
            await Assert.That(result.LengthMeasuredOnBasis).IsTrue();
            await Assert.That(result.SourceDomain).IsEqualTo(domain);
            await Assert.That(result.Surface).IsTypeOf<OffsetSurface3d>();
            var grown = (OffsetSurface3d)result.Surface!;
            await Assert.That(grown.Distance).IsEqualTo(offset.Distance);
            await Assert.That(grown.Basis).IsTypeOf<BSplineSurface>();
            if (side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU)
            {
                var tip = SideMiddle(result.Domain, side);
                var end = grown.Evaluate(tip.X, tip.Y);
                var joint = SideMiddle(result.SourceDomain, side);
                var start = grown.Evaluate(joint.X, joint.Y);
                var angularSpan = Math.Atan2(start.X * end.Y - start.Y * end.X, start.X * end.X + start.Y * end.Y);
                await Assert.That(Math.Abs(angularSpan) * 2.5).IsEqualTo(1.25).Within(3e-9);
            }
        }
        else
        {
            await Assert.That(result.LengthMeasuredOnBasis).IsFalse();
            await Assert.That(result.Surface).IsTypeOf<BSplineSurface>();
            var map = result.SourceSplineForm!;
            var input = new Point2d(.3, 1.3);
            var parameter = map.ToSplineParameters(input);
            await Assert.That(result.Surface!.Evaluate(parameter.X, parameter.Y).OffsetFrom(surface.Evaluate(input.X, input.Y)).Length)
                .IsLessThan(1e-12);
        }

        var original = SideMiddle(result.SourceDomain, side);
        var outside = SideMiddle(result.Domain, side);
        var fractions = new[] { 0d, .3, .7, 1d };
        for (var i = 0; i < fractions.Length; i++)
        {
            var u = double.Lerp(original.X, outside.X, fractions[i]);
            var v = double.Lerp(original.Y, outside.Y, fractions[i]);
            var row = 2 + 3 * i;
            await Assert.That(result.Surface!.Evaluate(u, v).OffsetFrom(new(expected[row], expected[row + 1], expected[row + 2])).Length)
                .IsLessThan(8e-9);
        }
    }

    [Test]
    public async Task Should_widen_nested_analytic_offsets_using_only_the_innermost_basis_length()
    {
        var original = new OffsetSurface3d(new OffsetSurface3d(Cylinder, .5), -.2);
        var result = original.ExtendBoundaryByCertifiedDistance(RadialDomain, .6, SurfaceBoundarySides.MaximumU);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.Domain.Max.X).IsEqualTo(Math.PI / 2 + .3).Within(2e-15);
        await Assert.That(result.LengthMeasuredOnBasis).IsTrue();
        var outer = (OffsetSurface3d)result.Surface!;
        var inner = (OffsetSurface3d)outer.Basis;
        await Assert.That(ReferenceEquals(inner.Basis, Cylinder)).IsTrue();
        await Assert.That(outer.Distance).IsEqualTo(-.2);
        await Assert.That(inner.Distance).IsEqualTo(.5);
        var tip = outer.Evaluate(result.Domain.Max.X, 1.5).OffsetFrom(ConeFrame.Origin);
        await Assert.That(double.Hypot(tip.X, tip.Y)).IsEqualTo(2.3).Within(2e-15);
    }

    [Test]
    public async Task Should_leave_an_ask_below_chart_resolution_and_keep_a_conical_apex_during_sweep_widening()
    {
        var source = new PlanarSurface3d(default, new(2, 0, 0), new(1, 3, 0));
        var tiny = source.ExtendBoundaryByCertifiedDistance(Unit, 1e-30, SurfaceBoundarySides.MaximumU);
        await Assert.That(tiny.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.BelowParameterResolution);
        await Assert.That(ReferenceEquals(source, tiny.Surface)).IsTrue();

        var cone = new ConeSurface3d(default, 0, Math.PI / 4);
        var u = cone.ExtendBoundaryByCertifiedDistance(Unit, .1, SurfaceBoundarySides.MaximumU);
        await Assert.That(u.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(u.Domain.Max.X).IsEqualTo(1.2).Within(1e-14);
        var v = cone.ExtendBoundaryByCertifiedDistance(Unit, .1, SurfaceBoundarySides.MaximumV);
        await Assert.That(v.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.PastApex);
        await Assert.That(v.WorkableDistance).IsNull();
    }

    private static async Task CheckLength(SurfaceSideLength length, double requested, double nativeLower, double nativeUpper)
    {
        var tolerance = 1e-9 * requested;
        await Assert.That(length.Converged).IsTrue();
        await Assert.That(length.Lower).IsGreaterThanOrEqualTo(requested - tolerance);
        await Assert.That(length.Upper).IsLessThanOrEqualTo(requested + tolerance);
        await Assert.That(length.Lower).IsLessThanOrEqualTo(nativeUpper + tolerance);
        await Assert.That(length.Upper).IsGreaterThanOrEqualTo(nativeLower - tolerance);
    }

    private static (ISurface3d Surface, Bounds2d Bounds, SurfaceBoundarySides Side, CertifiedSurfaceContinuation Mode)
        CreateCase(string name)
    {
        const SurfaceBoundarySides minU = SurfaceBoundarySides.MinimumU, maxU = SurfaceBoundarySides.MaximumU;
        const SurfaceBoundarySides minV = SurfaceBoundarySides.MinimumV, maxV = SurfaceBoundarySides.MaximumV;
        const CertifiedSurfaceContinuation tangent = CertifiedSurfaceContinuation.Tangent;
        const CertifiedSurfaceContinuation natural = CertifiedSurfaceContinuation.Natural;
        var planeDomain = new Bounds2d(0, 0, 1, 4);
        return name switch
        {
            "scaled-plane-high" => (Plane, planeDomain, maxU, tangent),
            "scaled-plane-low" => (Plane, planeDomain, minV, CertifiedSurfaceContinuation.Curvature),
            "plane-trimmed" => (new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), planeDomain, maxU, natural),
            "cylinder-sweep" or "over-turn" => (Cylinder, RadialDomain, maxU, natural),
            "cylinder-height" => (Cylinder, RadialDomain, minV, tangent),
            "cylinder-tangent" => (Cylinder, RadialDomain, maxU, tangent),
            "cone-slant" => (Cone, RadialDomain, minV, natural),
            "past-apex" => (Cone, RadialDomain, maxV, natural),
            "sphere-sweep" => (Sphere, SphereDomain, minU, natural),
            "sphere-pole" or "past-pole" => (Sphere, SphereDomain, maxV, natural),
            "torus-sweep" => (Torus, TorusDomain, maxU, natural),
            "torus-tube" => (Torus, TorusDomain, minV, natural),
            "offset-high" => (CreateOffset(), Unit, maxU, natural),
            "offset-low" => (CreateOffset(), Unit, minU, natural),
            "offset-height" => (CreateOffset(), Unit, maxV, tangent),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static OffsetSurface3d CreateOffset()
    {
        var weight = Math.Sqrt(.5);
        return new(new BSplineSurface(2, 1, [new(2, 0, 0), new(2, 0, 1), new(2, 2, 0), new(2, 2, 1),
            new(0, 2, 0), new(0, 2, 1)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, weight, weight, 1, 1]), .5);
    }

    private static Point2d SideMiddle(Bounds2d box, SurfaceBoundarySides side) => side switch
    {
        SurfaceBoundarySides.MinimumU => new(box.Min.X, box.Midpoint.Y),
        SurfaceBoundarySides.MaximumU => new(box.Max.X, box.Midpoint.Y),
        SurfaceBoundarySides.MinimumV => new(box.Midpoint.X, box.Min.Y),
        _ => new(box.Midpoint.X, box.Max.Y),
    };

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("analytic_boundary_extension", "TEDTOOLKIT_ANALYTIC_BOUNDARY_EXTENSION_REFERENCE");
}
