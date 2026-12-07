namespace TedToolkit.Geometry.Tests;

internal sealed class WrappedGeometryValidationTests
{
    private const int Volume = 22001;
    private const int Bend = 22006;
    private const int Unbend = 22010;
    private const int Twist = 22011;
    private const int EmbeddedSurface = 15218;
    private const int OffsetSurface = 15400;
    private static readonly Frame3d Frame = Frame3d.Identity;
    private static readonly Bounds2d Domain = new(0, 0, 1, 1);
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly AffineVolume Identity = new(Transform3d.Identity);

    [Test]
    public async Task Should_identify_each_failing_volume_stage()
    {
        var native = await ReadNative();
        (string Name, VolumeMap3d Map, VolumeMapGeometryIssues Issue, int Kind, int Test)[] cases =
        [
            ("volume-bend", new BendVolume(Frame, 2, 1e-5), VolumeMapGeometryIssues.None, Bend, 6),
            ("volume-bend-zone", new BendVolume(Frame, 2, 9e-6), VolumeMapGeometryIssues.SingularityToleranceBelowZone, Bend, 6),
            ("volume-unbend-zone", new UnbendVolume(Frame, 2, 0), VolumeMapGeometryIssues.SingularityToleranceBelowZone, Unbend, 6),
            ("volume-twist-negative", new TwistVolume(Frame, -.25, .25), VolumeMapGeometryIssues.None, Twist, 5),
            ("volume-short-twist", new TwistVolume(Frame, -.249, .25), VolumeMapGeometryIssues.TwistPeriodBelowMinimum, Twist, 5),
        ];
        foreach (var (name, map, issue, kind, test) in cases)
        {
            var findings = map.CheckGeometry();
            var row = native[name];
            await Assert.That(findings.Length == 0).IsEqualTo(row[0] == 1).Because(name);
            if (findings.Length != 0)
            {
                await Assert.That(Failed(row, kind, test, 0)).IsTrue().Because(name);
                await Assert.That(findings.Single()).IsEqualTo(new VolumeMapGeometryFinding(0, issue)).Because(name);
            }
        }

        var chain = new TwistVolume(Frame, 2).Then(new BendVolume(Frame, 2, 9e-6)).Then(new TwistVolume(Frame, -.249, .25));
        var chainFindings = chain.CheckGeometry();
        var chainRow = native["volume-chain"];
        await Assert.That(Failed(chainRow, Volume, 0, 0)).IsTrue();
        await Assert.That(Failed(chainRow, Bend, 6, 1)).IsTrue();
        await Assert.That(Failed(chainRow, Twist, 5, 2)).IsTrue();
        await Assert.That(chainFindings.Length).IsEqualTo(2);
        await Assert.That(chainFindings[0]).IsEqualTo(new VolumeMapGeometryFinding(1, VolumeMapGeometryIssues.SingularityToleranceBelowZone));
        await Assert.That(chainFindings[1]).IsEqualTo(new VolumeMapGeometryFinding(2, VolumeMapGeometryIssues.TwistPeriodBelowMinimum));
        await Assert.That(Failed(native["volume-bad-neutral"], Bend, 5, 0)).IsTrue();
        await Assert.That(() => new BendVolume(Frame, .01, .02)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_check_embedded_source_and_volume_independently()
    {
        var native = await ReadNative();
        var point = new Point3d(1, 2, 3);
        var patch = new BSplineSurface(1, 1, [point, point, point, point], [0, 0, 1, 1], [0, 0, 1, 1]);
        foreach (var (name, source, tolerance) in new (string, ISurface3d, double)[]
        {
            ("embedded-valid", Plane, 1e-5),
            ("embedded-bad-volume", Plane, 9e-6),
            ("embedded-point", patch, 1e-5),
            ("embedded-both", patch, 9e-6),
        })
        {
            var result = new SurfaceInVolume3d(source, Domain, new BendVolume(Frame, 2, tolerance)).CheckGeometry();
            var row = native[name];
            await Assert.That(result.IsValid).IsEqualTo(row[0] == 1).Because(name);
            await Assert.That(result.SourceStatus).IsEqualTo(Failed(row, EmbeddedSurface, 0, 0)
                ? EmbeddedSurfaceSourceStatus.Invalid : EmbeddedSurfaceSourceStatus.Valid).Because(name);
            await Assert.That(result.VolumeFindings.Length).IsEqualTo(Failed(row, EmbeddedSurface, 1, 0) ? 1 : 0).Because(name);
        }

        var ownedGeometry = new SurfaceInVolume3d(Plane, Domain, Identity);
        var borrowed = native["embedded-borrowed"];
        for (var test = 2; test <= 5; test++)
            await Assert.That(Failed(borrowed, EmbeddedSurface, test, 0)).IsTrue();
        await Assert.That(ownedGeometry.CheckGeometry().IsValid).IsTrue();
        var invalidInner = new SurfaceInVolume3d(Plane, Domain, new BendVolume(Frame, 2, 0));
        await Assert.That(new SurfaceInVolume3d(invalidInner, Domain, Identity).CheckGeometry().SourceStatus)
            .IsEqualTo(EmbeddedSurfaceSourceStatus.Invalid);
        var unsupported = new SurfaceInVolume3d(new SphereSurface3d(Frame, 2), Domain, Identity);
        await Assert.That(unsupported.CheckGeometry().SourceStatus).IsEqualTo(EmbeddedSurfaceSourceStatus.Unmeasured);
        await Assert.That(() => ownedGeometry.CheckGeometry(new CancellationToken(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_distinguish_regular_collapsed_and_overlapping_offset_interiors()
    {
        var native = await ReadNative();
        var cylinder = new CylinderSurface3d(Frame, 2);
        var cylinderDomain = new Bounds2d(Math.PI / 12, 0, 7 * Math.PI / 9, 3);
        var planeOffset = new OffsetSurface3d(Plane, .2);
        var cylinderOffset = new OffsetSurface3d(cylinder, .2);
        var collapsed = new OffsetSurface3d(cylinder, -2);
        foreach (var (name, offset, domain, expected) in new (string, OffsetSurface3d, Bounds2d, OffsetSurfaceInteriorGeometry)[]
        {
            ("offset-plane", planeOffset, Domain, OffsetSurfaceInteriorGeometry.Clear),
            ("offset-cylinder", cylinderOffset, cylinderDomain, OffsetSurfaceInteriorGeometry.Clear),
            ("offset-collapsed-cylinder", collapsed, cylinderDomain, OffsetSurfaceInteriorGeometry.Collapsed),
        })
        {
            await Assert.That(native[name][0]).IsEqualTo(1).Because(name);
            await Assert.That(Failed(native[name], OffsetSurface, 2, 0)).IsFalse().Because(name);
            await Assert.That(offset.CheckInteriorGeometry(domain)).IsEqualTo(expected).Because(name);
        }
        await Assert.That(collapsed.Evaluate(.5, 1).OffsetFrom(collapsed.Evaluate(2, 1)).Length).IsLessThan(1e-14);
        var nested = new OffsetSurface3d(new OffsetSurface3d(cylinder, -3), 1);
        await Assert.That(nested.CheckInteriorGeometry(cylinderDomain)).IsEqualTo(OffsetSurfaceInteriorGeometry.Clear);
        await Assert.That(Math.Abs(nested.Evaluate(0, 1).X)).IsEqualTo(2);
        await Assert.That(new OffsetSurface3d(collapsed, .2).CheckInteriorGeometry(cylinderDomain))
            .IsEqualTo(OffsetSurfaceInteriorGeometry.Collapsed);
        await Assert.That(cylinderOffset.CheckInteriorGeometry(new(.2, 0, .2 + Math.Tau, 3))).IsEqualTo(OffsetSurfaceInteriorGeometry.Clear);
        await Assert.That(cylinderOffset.CheckInteriorGeometry(new(.2, 0, .3 + Math.Tau, 3))).IsEqualTo(OffsetSurfaceInteriorGeometry.Overlapping);
    }

    [Test]
    public async Task Should_bound_mixed_nesting_at_the_same_limits_as_solidcore()
    {
        var native = await ReadNative();
        ISurface3d offsets = Plane;
        ISurface3d mixed = Plane;
        ICurve3d curve = new LineSegment3d(default, new(1, 0, 0));
        var offsetCount = (int)native["offset-depth"][0];
        var mixedCount = (int)native["mixed-depth"][0];
        await Assert.That(offsetCount).IsEqualTo(mixedCount);
        for (var i = 0; i < offsetCount; i++)
        {
            offsets = new OffsetSurface3d(offsets, .1);
            mixed = i % 2 == 0 ? new SurfaceInVolume3d(mixed, Domain, Identity) : new OffsetSurface3d(mixed, 0);
            if (i < offsetCount - 1)
                curve = OffsetCurve(curve);
        }
        await Assert.That(offsets.Evaluate(.3, .5).Z).IsGreaterThan(3);
        await Assert.That(native["offset-depth"][1]).IsEqualTo(1);
        await Assert.That(() => new OffsetSurface3d(offsets, .1)).Throws<ArgumentException>();
        await Assert.That(native["mixed-depth"][1]).IsEqualTo(1);
        await Assert.That(() => new SurfaceInVolume3d(mixed, Domain, Identity)).Throws<ArgumentException>();
        await Assert.That(mixed.Evaluate(.3, .5).IsFinite).IsTrue();

        var trim = new CurveBoundedSurface3d(Plane, [curve], [], true);
        await Assert.That(trim.SpatialBoundaries.Count).IsEqualTo((int)native["trim-depth"][0]);
        var tooDeep = OffsetCurve(curve);
        await Assert.That(native["trim-depth"][1]).IsEqualTo(1);
        await Assert.That(() => new CurveBoundedSurface3d(Plane, [tooDeep], [], true)).Throws<ArgumentException>();

        VolumeMap3d maps = Identity;
        for (var i = 1; i < 32; i++)
            maps = maps.Then(Identity);
        var embedded = new SurfaceInVolume3d(Plane, Domain, maps);
        await Assert.That(native["volume-depth"][0]).IsEqualTo(1);
        await Assert.That(embedded.Evaluate(.3, .5)).IsEqualTo(Plane.Evaluate(.3, .5));
        var standalone = maps.Then(Identity);
        await Assert.That(standalone.Evaluate(new(.3, .5, 0))).IsEqualTo(new Point3d(.3, .5, 0));
        await Assert.That(native["volume-depth"][1]).IsEqualTo(1);
        await Assert.That(() => new SurfaceInVolume3d(Plane, Domain, standalone)).Throws<ArgumentException>();
        await Assert.That(() => new CurveInVolume3d(new LineSegment3d(default, new(1, 0, 0)), standalone)).Throws<ArgumentException>();
        await Assert.That(native["volume-depth"][2]).IsEqualTo(1);
        await Assert.That(() => standalone.Then(Identity)).Throws<ArgumentException>();

        var chain = new CompositeCurve3d([new(new LineSegment3d(default, new(1, 0, 0)))]);
        for (var i = 1; i < offsetCount; i++)
            chain = new([new(chain)]);
        var shift = new Transform3d(new(1, 2, 3), new(1, 0, 0), new(0, 1, 0), new Vector3d(0, 0, 1));
        var moved = chain.Transform(shift);
        await Assert.That(moved.Evaluate(.5)).IsEqualTo(new Point3d(1.5, 2, 3));
        await Assert.That(() => new CurveBoundedSurface3d(Plane, [moved], [], true)).Throws<ArgumentException>();
    }

    private static ICurve3d OffsetCurve(ICurve3d curve) => new OffsetCurve3d(curve, new(0, 0, 1), .1);

    private static bool Failed(double[] row, int kind, int test, int subject)
    {
        for (var index = 1; index < row.Length; index += 3)
            if (row[index] == kind && row[index + 1] == test && row[index + 2] == subject)
                return true;
        return false;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("wrapped_geometry_validation", "TEDTOOLKIT_WRAPPED_GEOMETRY_VALIDATION_SOLIDCORE_REFERENCE");
}
