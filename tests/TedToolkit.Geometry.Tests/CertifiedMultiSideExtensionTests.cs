namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedMultiSideExtensionTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("spline-all", 1d)]
    [Arguments("spline-one", 1d)]
    [Arguments("spline-tiny", 1e-12)]
    [Arguments("collapsed", .5)]
    [Arguments("offset", .2)]
    [Arguments("plane-unbounded", 1d)]
    [Arguments("plane-widened", 1d)]
    [Arguments("plane-spline", 1d)]
    [Arguments("cylinder-full", 1d)]
    [Arguments("cylinder-capped", 5d)]
    public async Task Should_extend_selected_sides_in_solidcore_order_and_remeasure_the_final_surface(string name, double distance)
    {
        var expected = (await Native())[name];
        var (source, domain, selected, mode) = Create(name);
        var result = source.ExtendBoundariesByCertifiedDistance(domain, distance, selected, mode,
            keepPlaneAsSpline: name == "plane-spline");
        await Assert.That(result.Failure).IsNull();
        switch ((int)expected[0])
        {
            case 1:
                await Assert.That(result.Surface).IsTypeOf<BSplineSurface>();
                break;
            case 2:
                await Assert.That(result.Surface).IsTypeOf<PlanarSurface3d>();
                break;
            case 3:
                await Assert.That(result.Surface).IsTypeOf<OffsetSurface3d>();
                await Assert.That(result.LengthMeasuredOnBasis).IsTrue();
                break;
        }

        await Assert.That(result.Sides.Count).IsEqualTo(4);
        for (var i = 0; i < result.Sides.Count; i++)
        {
            var index = 3 + i * 3;
            var item = result.Sides[i];
            await Assert.That((int)item.Status).IsEqualTo((int)expected[index]);
            if (item.Length is not { } length)
                continue;
            var tolerance = 3e-9 * distance;
            await Assert.That(length.Converged).IsTrue();
            await Assert.That(length.Upper).IsGreaterThanOrEqualTo(expected[index + 1] - tolerance);
            await Assert.That(length.Lower).IsLessThanOrEqualTo(expected[index + 2] + tolerance);
        }

        if (name is "plane-unbounded" or "spline-tiny")
        {
            await Assert.That(ReferenceEquals(result.Surface, source)).IsTrue();
            await Assert.That(result.Domain).IsEqualTo(domain);
        }
        if (name == "plane-unbounded")
            return;

        var grown = result.Domain;
        if (name is not ("cylinder-full" or "cylinder-capped"))
        {
            await Assert.That(grown.Min.X).IsEqualTo(expected[15]).Within(6e-9);
            await Assert.That(grown.Min.Y).IsEqualTo(expected[16]).Within(6e-9);
            await Assert.That(grown.Max.X).IsEqualTo(expected[17]).Within(6e-9);
            await Assert.That(grown.Max.Y).IsEqualTo(expected[18]).Within(6e-9);
        }
        for (var i = 0; i < result.Sides.Count; i++)
        {
            var uv = Midpoint(grown, result.Sides[i].Side);
            var point = result.Surface.Evaluate(uv.X, uv.Y);
            var at = 19 + i * 3;
            await Assert.That(point.OffsetFrom(new(expected[at], expected[at + 1], expected[at + 2])).Length).IsLessThan(1e-8);
        }
        if (name == "plane-spline")
        {
            var net = (BSplineSurface)result.Surface;
            await Assert.That(net.ControlPoints.Length).IsEqualTo(4);
            await Assert.That(net.Evaluate(.3, 1).OffsetFrom(source.Evaluate(.3, 1)).Length).IsLessThan(1e-14);
        }
        if (name == "collapsed")
        {
            var net = (BSplineSurface)result.Surface;
            foreach (var side in new[] { SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV })
            {
                var reach = net.GetLengthAcrossSide(side, domain);
                await Assert.That(reach.Lower).IsEqualTo(.5).Within(1e-10);
            }
        }
    }

    [Test]
    public async Task Should_keep_periodic_coordinates_on_the_extended_cartesian_spline()
    {
        var form = SurfaceSplineForm.Create(new CylinderFaceLabel(default, 2), new(0, 0, Math.Tau, 3));
        var wrapped = new PeriodicSplineSurface3d(form.Spline).WithPeriodicAxes(true, false);
        var result = wrapped.ExtendBoundariesByCertifiedDistance(form.ModeledDomain, 1);
        await Assert.That(result.Failure).IsNull();
        await Assert.That(result.Sides[0].Status).IsEqualTo(CertifiedSideExtensionStatus.Closed);
        await Assert.That(result.Sides[1].Status).IsEqualTo(CertifiedSideExtensionStatus.Closed);
        var net = (PeriodicSplineSurface3d)result.Surface;
        await Assert.That(net.IsPeriodicU).IsTrue();
        await Assert.That(net.DomainV.Min).IsEqualTo(-1).Within(1e-10);
        await Assert.That(net.DomainV.Max).IsEqualTo(4).Within(1e-10);
        var u = net.DomainU.Midpoint + .137;
        var v = 3.5;
        var round = net.Evaluate(u + net.DomainU.Length, v);
        await Assert.That(round.OffsetFrom(net.Evaluate(u, v)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_bound_rounding_and_measure_the_stored_bilinear_plane_form()
    {
        var plane = new PlanarSurface3d(new(1e5, -2e5, 3e4), new(2, .1, 0), new(1, 3, .2));
        var result = plane.ExtendBoundariesByCertifiedDistance(Unit, .75, keepPlaneAsSpline: true);
        await Assert.That(result.Failure).IsNull();
        await Assert.That(result.MaximumConstructionError).IsGreaterThan(0);
        await Assert.That(result.MaximumSourceError).IsGreaterThan(0);
        var spline = (BSplineSurface)result.Surface;
        foreach (var side in result.Sides)
            await Assert.That(side.Length!.Value).IsEqualTo(spline.GetLengthAcrossSide(side.Side, Unit, 5e-10));
        await Assert.That(spline.Evaluate(.31, .67).OffsetFrom(plane.Evaluate(.31, .67)).Length)
            .IsLessThanOrEqualTo(result.MaximumSourceError);
    }

    [Test]
    [Arguments("cone-capped", 5d)]
    [Arguments("sphere-capped", 5d)]
    [Arguments("sphere-pole-row", 1d)]
    [Arguments("torus-small", 1.5)]
    [Arguments("torus-tube-cap", 2d)]
    public async Task Should_rebuild_the_added_controls_on_their_analytic_support(string name, double distance)
    {
        var expected = (await Native())[name];
        var (source, initial, asked, mode) = RadialCase(name);
        var result = source.ExtendBoundariesByCertifiedDistance(initial, distance, asked, mode);
        await Assert.That(result.Failure).IsNull();
        var form = result.SourceSplineForm!;
        var before = form.Spline.Extract(form.ModeledDomain);
        var after = (BSplineSurface)result.Surface;
        var face = result.SourceDomain;
        for (var i = 0; i < result.Sides.Count; i++)
        {
            var key = 3 + i * 3;
            var side = result.Sides[i];
            await Assert.That((int)side.Status).IsEqualTo((int)expected[key]);
            if (side.Length is not { } length)
                continue;
            var slack = 3e-9 * distance;
            await Assert.That(length.Converged).IsTrue();
            await Assert.That(length.Upper).IsGreaterThanOrEqualTo(expected[key + 1] - slack);
            await Assert.That(length.Lower).IsLessThanOrEqualTo(expected[key + 2] + slack);
        }
        foreach (var s in new[] { 0d, .21, .45, .7, 1 })
        foreach (var t in new[] { 0d, .17, .54, .83, 1 })
        {
            var u = face.U.Evaluate(s);
            var v = face.V.Evaluate(t);
            await Assert.That(after.Evaluate(u, v).OffsetFrom(before.Evaluate(u, v)).Length)
                .IsLessThanOrEqualTo(result.MaximumSourceError + 3e-12);
            var point = after.Evaluate(result.Domain.U.Evaluate(s), result.Domain.V.Evaluate(t));
            await Assert.That(RadialResidual(source, point)).IsLessThan(3e-11);
        }
        if (source is ConeSurface3d)
        {
            await Assert.That(after.KnotsV.Length).IsEqualTo(4);
            await Assert.That(result.Domain.Max.Y).IsEqualTo(2).Within(3e-9);
            var tip = after.Evaluate(result.Domain.Midpoint.X, result.Domain.Max.Y);
            await Assert.That(tip.OffsetFrom(new(0, 0, 2)).Length).IsLessThan(3e-9);
        }
        else
        {
            var stepU = result.Domain.Min.X < face.Min.X ? 2 : 0;
            var stepV = result.Domain.Min.Y < face.Min.Y ? 2 : 0;
            for (var u = 0; u < before.ControlPointCountU; u++)
            for (var v = 0; v < before.ControlPointCountV; v++)
            {
                var oldIndex = u * before.ControlPointCountV + v;
                var newIndex = (u + stepU) * after.ControlPointCountV + v + stepV;
                await Assert.That(after.ControlPoints[newIndex]).IsEqualTo(before.ControlPoints[oldIndex]);
                await Assert.That(after.Weights[newIndex]).IsEqualTo(before.Weights[oldIndex]);
            }
        }
    }

    [Test]
    public async Task Should_reconstruct_a_toroidal_offset_on_its_extended_basis()
    {
        var expected = (await Native())["torus-offset"];
        var (source, face, _, _) = RadialCase("torus-small");
        var result = new OffsetSurface3d(source, .2).ExtendBoundariesByCertifiedDistance(face, .25,
            continuation: CertifiedSurfaceContinuation.Tangent);
        await Assert.That(result.Failure).IsNull();
        await Assert.That(result.LengthMeasuredOnBasis).IsTrue();
        var offset = (OffsetSurface3d)result.Surface;
        await Assert.That(offset.Basis).IsTypeOf<BSplineSurface>();
        await Assert.That(offset.Distance).IsEqualTo(.2);
        for (var i = 0; i < result.Sides.Count; i++)
        {
            var length = result.Sides[i].Length!.Value;
            await Assert.That((int)result.Sides[i].Status).IsEqualTo((int)expected[3 + i * 3]);
            await Assert.That(length.Upper).IsGreaterThanOrEqualTo(expected[4 + i * 3] - 1e-9);
            await Assert.That(length.Lower).IsLessThanOrEqualTo(expected[5 + i * 3] + 1e-9);
        }
        var uv = result.Domain.Max;
        var torus = (TorusSurface3d)source;
        await Assert.That(TubeRadius(torus, offset.Evaluate(uv.X, uv.Y))).IsEqualTo(2.2).Within(1e-10);
    }

    [Test]
    public async Task Should_continue_the_generator_of_a_revolution_and_keep_its_sweep_sides()
    {
        var line = new LineSegment3d(new(2, 0, 0), new(2, 0, 1));
        var revolution = new PlacedRevolutionSurface3d(line, default, new(0, 0, 1), Transform3d.Identity);
        var domain = new Bounds2d(0, 0, Math.PI / 2, 1);
        var result = revolution.ExtendBoundariesByCertifiedDistance(domain, .5, continuation: CertifiedSurfaceContinuation.Tangent);
        await Assert.That(result.Failure).IsNull();
        var expected = (await Native())["revolution-open"];
        for (var i = 0; i < result.Sides.Count; i++)
        {
            await Assert.That((int)result.Sides[i].Status).IsEqualTo((int)expected[3 + i * 3]);
            var uv = Midpoint(result.Domain, result.Sides[i].Side);
            var xyz = 19 + i * 3;
            await Assert.That(result.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(
                new(expected[xyz], expected[xyz + 1], expected[xyz + 2])).Length).IsLessThan(1e-9);
        }
        await Assert.That(result.Sides[0].Status).IsEqualTo(CertifiedSideExtensionStatus.AroundAxis);
        await Assert.That(result.Sides[1].Status).IsEqualTo(CertifiedSideExtensionStatus.AroundAxis);
        await Assert.That(result.Sides[2].Status).IsEqualTo(CertifiedSideExtensionStatus.Extended);
        await Assert.That(result.Sides[3].Status).IsEqualTo(CertifiedSideExtensionStatus.Extended);
        var at = result.SourceSplineForm!.ToSplineParameters(new(.48, .5));
        var point = result.Surface.Evaluate(at.X, 1.5);
        await Assert.That(point.OffsetFrom(revolution.Evaluate(.48, .5)).Length).IsEqualTo(1).Within(1e-10);
        await Assert.That(point.Z).IsEqualTo(1.5).Within(1e-10);
    }

    [Test]
    public async Task Should_refuse_an_unresolvable_knot_gap_and_verify_the_named_distance_across_all_sides()
    {
        var net = new List<Point3d>();
        foreach (var u in new[] { 0d, .5, 1 })
        foreach (var v in new[] { 0d, 1 })
            net.Add(new(2.009227715334107e-7 + 1e-6 * u, 8.538757715081911e-7 + 1e-6 * v,
                -7.006783908209526e-7 + 1e-6 * (.125 * u * v + .0625 * u * u)));
        var source = new BSplineSurface(2, 1, net.ToArray(), [-4, -4, -4, -2, -2, -2], [-2, -2, -.5, -.5]);
        var face = new Bounds2d(-4, -2, -2, -.5);
        const double requested = 5e7;
        const CertifiedSurfaceContinuation mode = CertifiedSurfaceContinuation.Ruled;
        var native = (await Native())["retry"][0];
        await Assert.That(native).IsGreaterThan(0);
        await Assert.That(native).IsLessThan(requested);

        var rejected = source.ExtendBoundariesByCertifiedDistance(face, requested, continuation: mode);
        var refusal = rejected.Failure!.Value;
        await Assert.That(refusal.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.DistanceNotCertified);
        await Assert.That(ReferenceEquals(rejected.Surface, source)).IsTrue();
        await Assert.That(rejected.Domain).IsEqualTo(face);
        var named = refusal.WorkableDistance!.Value;
        await Assert.That(named).IsGreaterThan(0);
        await Assert.That(named).IsLessThan(requested);
        var retried = source.ExtendBoundariesByCertifiedDistance(face, named, continuation: mode);
        await Assert.That(retried.Failure).IsNull();
        await Assert.That(retried.Sides.All(side => side.Status == CertifiedSideExtensionStatus.Extended)).IsTrue();
    }

    private static (ISurface3d Surface, Bounds2d Domain, SurfaceBoundarySides Sides, CertifiedSurfaceContinuation Mode)
        Create(string name)
    {
        const SurfaceBoundarySides all = SurfaceBoundarySides.All;
        const CertifiedSurfaceContinuation natural = CertifiedSurfaceContinuation.Natural;
        const CertifiedSurfaceContinuation tangent = CertifiedSurfaceContinuation.Tangent;
        return name switch
        {
            "spline-all" => (Quarter(), Unit, all, natural),
            "spline-one" => (Quarter(), Unit, SurfaceBoundarySides.MaximumV, tangent),
            "spline-tiny" => (Quarter(), Unit, SurfaceBoundarySides.MaximumU, natural),
            "collapsed" => (new BSplineSurface(2, 1, [default, default, new(1, 0, 0), new(1, 1, 0),
                new(2, 0, 0), new(2, 2, 0)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]), Unit, all, natural),
            "offset" => (new OffsetSurface3d(Quarter(), .2), Unit, all, natural),
            "plane-unbounded" => (new PlanarSurface3d(new(0, 0, 3), new(1, 0, 0), new(0, 1, 0)),
                Bounds2d.Unbounded, all, tangent),
            "plane-widened" or "plane-spline" => (new PlanarSurface3d(default, new(2, 0, 0), new(0, .5, 0)),
                new(0, 0, 1, 4), all, tangent),
            "cylinder-full" => (new CylinderSurface3d(default, 2), new(0, 0, Math.Tau, 3), all, natural),
            "cylinder-capped" => (new CylinderSurface3d(default, 2), new(0, 0, Math.PI / 2, 3),
                SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MaximumU, CertifiedSurfaceContinuation.Curvature),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static BSplineSurface Quarter()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(2, 0, 0), new(2, 0, 1), new(2, 2, 0), new(2, 2, 1), new(0, 2, 0), new(0, 2, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
    }

    private static (ISurface3d Surface, Bounds2d Domain, SurfaceBoundarySides Sides, CertifiedSurfaceContinuation Mode)
        RadialCase(string name)
    {
        const SurfaceBoundarySides all = SurfaceBoundarySides.All;
        const CertifiedSurfaceContinuation natural = CertifiedSurfaceContinuation.Natural;
        var quarter = Math.PI / 2;
        return name switch
        {
            "cone-capped" => (new ConeSurface3d(default, 2, -Math.PI / 4),
                new(0, 0, quarter, 1), all, CertifiedSurfaceContinuation.Tangent),
            "sphere-capped" => (new SphereSurface3d(default, 2),
                new(0, -Math.PI / 4, quarter, Math.PI / 4), all, CertifiedSurfaceContinuation.Curvature),
            "sphere-pole-row" => (new SphereSurface3d(default, 10), new(0, 0, Math.PI, quarter),
                all ^ SurfaceBoundarySides.MinimumV, natural),
            "torus-small" => (new TorusSurface3d(TranslatedTorusFrame(), 6, 2),
                new(0, Math.PI / 6, Math.PI / 45, Math.PI / 5), all, natural),
            "torus-tube-cap" => (new TorusSurface3d(default, 5, 1), new(0, 0, quarter, 3 * quarter),
                SurfaceBoundarySides.MaximumV, natural),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static double RadialResidual(ISurface3d surface, Point3d point)
    {
        if (surface is SphereSurface3d sphere)
            return Math.Abs(point.OffsetFrom(sphere.Frame.Origin).Length - sphere.Radius);
        if (surface is ConeSurface3d cone)
            return Math.Abs(double.Hypot(point.X, point.Y) - (cone.RadiusAtOrigin + point.Z * cone.Slope));
        var torus = (TorusSurface3d)surface;
        return Math.Abs(TubeRadius(torus, point) - torus.MinorRadius);
    }

    private static double TubeRadius(TorusSurface3d torus, Point3d point)
    {
        var local = torus.Frame.ToLocal(point);
        return double.Hypot(double.Hypot(local.X, local.Y) - torus.MajorRadius, local.Z);
    }

    private static Frame3d TranslatedTorusFrame()
    {
        if (!Frame3d.TryCreate(new(800, -300, 900), new(0, 0, 1), new(1, 0, 0), out var frame))
            throw new InvalidOperationException("The fixture frame could not be constructed.");
        return frame;
    }

    private static Point2d Midpoint(Bounds2d bounds, SurfaceBoundarySides side) => side switch
    {
        SurfaceBoundarySides.MinimumU => new(bounds.Min.X, bounds.Midpoint.Y),
        SurfaceBoundarySides.MaximumU => new(bounds.Max.X, bounds.Midpoint.Y),
        SurfaceBoundarySides.MinimumV => new(bounds.Midpoint.X, bounds.Min.Y),
        _ => new(bounds.Midpoint.X, bounds.Max.Y),
    };

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("surface_side_extensions", "TEDTOOLKIT_SURFACE_SIDE_EXTENSIONS_REFERENCE");
}
