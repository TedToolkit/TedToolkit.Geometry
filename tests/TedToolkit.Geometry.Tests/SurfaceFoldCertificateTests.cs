namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceFoldCertificateTests
{
    private static readonly Frame3d Frame = Frame3d.Identity;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d Wide = new(0, 0, 1.5, 1);
    private static readonly Bounds2d Radial = new(0, 0, Math.PI / 2, 1);
    private static readonly Bounds2d SphereDomain = Angles(0, -45, 90, 90);
    private static readonly Bounds2d TorusDomain = Angles(0, 0, 90, 60);

    [Test]
    [Arguments("plane", SurfaceFoldStatus.Proved)]
    [Arguments("invalid-domain", SurfaceFoldStatus.InvalidDomain)]
    [Arguments("sphere-rim", SurfaceFoldStatus.Proved)]
    [Arguments("sphere-past-pole", SurfaceFoldStatus.AnalyticTurnsBack)]
    [Arguments("cylinder-turn", SurfaceFoldStatus.Proved)]
    [Arguments("cone-short", SurfaceFoldStatus.Proved)]
    [Arguments("cone-apex", SurfaceFoldStatus.AnalyticVanishes)]
    [Arguments("cone-past-apex", SurfaceFoldStatus.AnalyticTurnsBack)]
    [Arguments("torus-full-tube", SurfaceFoldStatus.Proved)]
    [Arguments("spindle-fold", SurfaceFoldStatus.AnalyticTurnsBack)]
    public async Task Should_certify_analytic_continuations_using_their_normal_sign(string name, SurfaceFoldStatus expected)
    {
        var native = (await ReadNative())[name];
        var cone = new ConeSurface3d(Frame, 1, Math.PI / 4);
        var sphere = new SphereSurface3d(Frame, 2);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        (ISurface3d Surface, Bounds2d Natural, Bounds2d Candidate) data = name switch
        {
            "plane" => (plane, Unit, Wide),
            "invalid-domain" => (plane, Unit, new(0, 0, 0, 1)),
            "sphere-rim" => (sphere, SphereDomain, Angles(-20, -60, 100, 90)),
            "sphere-past-pole" => (sphere, SphereDomain, Angles(0, -45, 90, 95)),
            "cylinder-turn" => (new CylinderSurface3d(Frame, 2), Radial, new(-Math.PI / 4, -1, 7 * Math.PI / 3, 2)),
            "cone-short" => (cone, Radial, new(0, -.8, Math.PI / 2, 1)),
            "cone-apex" => (cone, Radial, new(0, -1, Math.PI / 2, 1)),
            "cone-past-apex" => (cone, Radial, new(0, -1.25, Math.PI / 2, 1)),
            "torus-full-tube" => (new TorusSurface3d(Frame, 4, 1), TorusDomain, Angles(0, 0, 90, 360)),
            _ => (new ToroidalSurface3d(Frame, 1, 2), TorusDomain, Angles(0, 0, 90, 360)),
        };
        var result = SurfaceContinuationValidation.CertifyNoFold(data.Surface, data.Natural, data.Candidate);
        await Assert.That(result.IsProved).IsEqualTo(native[0] == 1);
        await Assert.That(result.Status).IsEqualTo(expected);
    }

    /// <summary>Checks both signed cone slopes on either side of the rounding band at an authored apex.</summary>
    [Test]
    [Arguments(1)]
    [Arguments(-1)]
    public async Task Should_allow_an_uncertain_apex_only_on_the_closed_natural_height_interval(int direction)
    {
        var cone = new ConeSurface3d(Frame, 1, direction * Math.PI / 4);
        var natural = Extent(0);
        var apex = Extent(1);
        await Assert.That(Status(natural, Extent(1 - 1e-13))).IsEqualTo(SurfaceFoldStatus.Proved);
        await Assert.That(Status(natural, Extent(1 - 1e-15))).IsEqualTo(SurfaceFoldStatus.AnalyticVanishes);
        await Assert.That(Status(natural, Extent(1 + 1e-15))).IsEqualTo(SurfaceFoldStatus.AnalyticVanishes);
        await Assert.That(Status(natural, Extent(1 + 1e-13))).IsEqualTo(SurfaceFoldStatus.AnalyticTurnsBack);
        await Assert.That(Status(apex, apex)).IsEqualTo(SurfaceFoldStatus.Proved);

        Bounds2d Extent(double extension) => direction > 0 ? new(0, -extension, Math.PI / 2, 1)
            : new(0, -1, Math.PI / 2, extension);
        SurfaceFoldStatus Status(Bounds2d original, Bounds2d candidate) =>
            SurfaceContinuationValidation.CertifyNoFold(cone, original, candidate).Status;
    }

    [Test]
    [Arguments("bilinear-short", SurfaceFoldStatus.Proved)]
    [Arguments("bilinear-fold", SurfaceFoldStatus.NormalNotProved)]
    [Arguments("cubic-edge", SurfaceFoldStatus.Proved)]
    [Arguments("collapsed-edge", SurfaceFoldStatus.Proved)]
    [Arguments("c0-fold", SurfaceFoldStatus.TurnBackAcrossKnot)]
    [Arguments("c0-crease", SurfaceFoldStatus.Proved)]
    [Arguments("rational-cylinder", SurfaceFoldStatus.Proved)]
    [Arguments("rational-weight", SurfaceFoldStatus.WeightNotPositive)]
    [Arguments("ulp-cut", SurfaceFoldStatus.Proved)]
    [Arguments("overflow", SurfaceFoldStatus.Proved)]
    public async Task Should_certify_the_end_span_and_check_orientation_across_knot_lines(string name, SurfaceFoldStatus expected)
    {
        var native = (await ReadNative())[name];
        var sheet = Sheet(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, .5, 0)]);
        (BSplineSurface Surface, Bounds2d Natural, Bounds2d Candidate) data = name switch
        {
            "bilinear-short" => (sheet, Unit, new(0, 0, 1.9, 1)),
            "bilinear-fold" => (sheet, Unit, new(0, 0, 2.5, 1)),
            "cubic-edge" => (Sheet(1, 3,
                [default, new(1d / 3, 0, 0), new(2d / 3, 0, 0), new(1, 1, 0),
                 new(1, 0, 0), new(4d / 3, 0, 0), new(5d / 3, 0, 0), new(2, 1, 0)]), Unit, new(0, -1, 1, 1)),
            "collapsed-edge" => (Sheet(2, 1,
                [default, default, new(.5, 0, 0), new(.5, 0, 0), new(1, 0, 0), new(1, 1, 0)]), Unit, new(-1, 0, 1, 1)),
            "c0-fold" => (Crease(0, 0), new(0, 0, .9, 1), Wide),
            "c0-crease" => (Crease(2, 1), new(0, 0, .9, 1), Wide),
            "rational-cylinder" => (CylinderSpline(), Unit, new(-.25, 0, 1.25, 1)),
            "rational-weight" => (new(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
                [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, .5, .5]), Unit, new(0, 0, 2.1, 1)),
            "ulp-cut" => (Affine(1), Unit, new(0, 0, 5.000000000000002, 2)),
            _ => (Affine(1e80), Unit, Wide),
        };
        var result = SurfaceContinuationValidation.CertifyNoFold(data.Surface, data.Natural, data.Candidate);
        await Assert.That(result.Status).IsEqualTo(expected);
        if (name == "overflow")
        {
            // The native dot product scales quadratically with the normal. The managed
            // proof tests against a unit vector and can keep the large case finite.
            await Assert.That(native[1]).IsEqualTo(6);
        }
        else
            await Assert.That(result.IsProved).IsEqualTo(native[0] == 1);

        if (name is "bilinear-fold" or "c0-fold")
        {
            await Assert.That(result.Parameters).IsNotNull();
            await Assert.That(result.Parameters!.Value.X).IsEqualTo(native[2]).Within(.02);
        }
    }

    [Test]
    [Arguments("extrusion-short", true)]
    [Arguments("extrusion-fold", false)]
    [Arguments("revolution-rim", true)]
    [Arguments("revolution-apex", false)]
    public async Task Should_prove_swept_surfaces_up_to_the_generator_fold(string name, bool proved)
    {
        var native = (await ReadNative())[name];
        var extruded = name.StartsWith("extrusion", StringComparison.Ordinal);
        ISurface3d surface = extruded ? new LinearExtrusionSurface3d(new BSplineCurve(2,
            [default, new(.5, 0, 0), new(2, 1, 0)], Clamped(2)), new(0, 1, 0))
            : new PlacedRevolutionSurface3d(new LineSegment3d(default, new(1, 0, 1)), default, new(0, 0, 1), Transform3d.Identity);
        var natural = extruded ? Unit : new Bounds2d(0, 0, Math.Tau, 1);
        var domain = extruded ? new Bounds2d(proved ? -.4 : -.6, 0, 1, 1) :
            new(0, proved ? 0 : -.02, Math.Tau, proved ? 1.02 : 1);
        var result = SurfaceContinuationValidation.CertifyNoFold(surface, natural, domain);
        await Assert.That(result.IsProved).IsEqualTo(native[0] == 1);
        await Assert.That(result.IsProved).IsEqualTo(proved);
        if (name == "extrusion-fold")
            await Assert.That(result.Parameters!.Value.X).IsEqualTo(-.5).Within(.02);
    }

    [Test]
    public async Task Should_honor_cancellation_and_report_unsupported_surfaces()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        await Assert.That(() => SurfaceContinuationValidation.CertifyNoFold(plane, Unit, Wide, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(SurfaceContinuationValidation.CertifyNoFold(new OffsetSurface3d(plane, .5), Unit, Wide).Status)
            .IsEqualTo(SurfaceFoldStatus.Unsupported);
        var flattened = new PlacedRevolutionSurface3d(new LineSegment3d(default, new(1, 0, 1)), default, new(0, 0, 1),
            new Transform3d(default, new(1, 0, 0), new(0, 1, 0), default(Vector3d)));
        await Assert.That(SurfaceContinuationValidation.CertifyNoFold(flattened, Unit, Wide).Status)
            .IsEqualTo(SurfaceFoldStatus.NormalNotProved);
    }

    [Test]
    public async Task Should_refuse_a_fold_between_samples_and_a_new_collapsed_edge()
    {
        var native = await ReadNative();
        var folded = Sheet(1, 3,
            [default, new(1d / 3, 0, 0), new(2d / 3, 1, 0), new(1, 67, 0),
             new(1, 0, 0), new(4d / 3, 0, 0), new(5d / 3, 1, 0), new(2, 67, 0)]);
        var result = SurfaceContinuationValidation.CertifyNoFold(folded, Unit, new(0, -1, 1, 1));
        await Assert.That(result.IsProved).IsEqualTo(native["between-samples"][0] == 1);
        await Assert.That(result.Status is SurfaceFoldStatus.NormalNotProved or SurfaceFoldStatus.TurnBackAcrossSide).IsTrue();
        await Assert.That(result.Parameters!.Value.Y).IsLessThan(0);
        var collapsed = Sheet(2, 1,
            [default, new(0, 1, 0), new(.5, 0, 0), new(.5, 2, 0), new(1, 0, 0), new(1, 4, 0)]);
        result = SurfaceContinuationValidation.CertifyNoFold(collapsed, Unit, new(-1, 0, 1, 1));
        await Assert.That(result.IsProved).IsEqualTo(native["new-collapsed-edge"][0] == 1);
        await Assert.That(result.Status).IsEqualTo(SurfaceFoldStatus.NormalNotProved);
        await Assert.That(result.Parameters!.Value.X).IsEqualTo(-1).Within(.01);
    }

    private static Bounds2d Angles(double u0, double v0, double u1, double v1) =>
        new(u0 * Math.PI / 180, v0 * Math.PI / 180, u1 * Math.PI / 180, v1 * Math.PI / 180);

    private static BSplineSurface Sheet(int u, int v, Point3d[] points) => new(u, v, points, Clamped(u), Clamped(v));

    private static double[] Clamped(int degree) => [.. Enumerable.Repeat(0d, degree + 1), .. Enumerable.Repeat(1d, degree + 1)];

    private static BSplineSurface Affine(double scale) =>
        Sheet(1, 1, [default, new(0, scale, 0), new(scale, 0, 0), new(scale, scale, 0)]);

    private static BSplineSurface Crease(double x, double z) => new(1, 1,
        [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(x, 0, z), new(x, 1, z)],
        [0, 0, 1, 2, 2], [0, 0, 1, 1]);

    private static BSplineSurface CylinderSpline()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1,
            [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1),
             new(0, 1, 0), new(0, 1, 1), new(-1, 1, 0), new(-1, 1, 1), new(-1, 0, 0), new(-1, 0, 1)],
            [0, 0, 0, .5, .5, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1, w, w, 1, 1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_fold_certificate", "TEDTOOLKIT_SURFACE_FOLD_SOLIDCORE_REFERENCE");
}
