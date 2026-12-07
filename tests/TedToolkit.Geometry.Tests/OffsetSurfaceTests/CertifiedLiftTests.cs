namespace TedToolkit.Geometry.Tests.OffsetSurfaceTests;

internal sealed class CertifiedLiftTests
{
    private static readonly ParameterInterval Unit = new(0, 1);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_full_offset_lift_including_an_interior_peak(bool planar)
    {
        ISurface3d basis = planar ? new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)) : Parabola();
        var offset = new OffsetSurface3d(basis, planar ? -.4 : .4);
        var uv = UvLine(new(.5, 0), new(.5, 1));
        var a = offset.Evaluate(.5, 0);
        var b = offset.Evaluate(.5, 1);
        const double tolerance = 1e-5;
        await Assert.That(offset.TryCertifyLift(uv, new LineSegment3d(a, b), Unit, tolerance, out var exactBound)).IsTrue();
        await Assert.That(exactBound).IsLessThan(tolerance);

        var accepted = Bump(.9 * tolerance);
        await Assert.That(offset.TryCertifyLift(uv, accepted, Unit, tolerance, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(.9 * tolerance - 1e-13);
        await Assert.That(bound).IsLessThanOrEqualTo(tolerance);

        var refused = Bump(1.15 * tolerance);
        await Assert.That(refused.Evaluate(.5).OffsetFrom(offset.Evaluate(.5, .5)).Length).IsLessThan(tolerance);
        await Assert.That(refused.Evaluate(1d / 3).OffsetFrom(offset.Evaluate(.5, 1d / 3)).Length).IsGreaterThan(tolerance);
        await Assert.That(offset.TryCertifyLift(uv, refused, Unit, tolerance, out _)).IsFalse();

        BSplineCurve Bump(double peak)
        {
            var control = a.Along(b.OffsetFrom(a), 1d / 3).Along(new Vector3d(0, 0, 1), 2.25 * peak);
            return new(3, [a, control, a.Along(b.OffsetFrom(a), 2d / 3), b], [0, 0, 0, 0, 1, 1, 1, 1]);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_a_rational_arc_lift_across_a_geometrically_smooth_knot(bool homogeneous)
    {
        var arc = Arc();
        ISurface3d basis = arc;
        if (homogeneous)
        {
            var controls = arc.ControlPoints.ToArray();
            var weights = arc.Weights.ToArray();
            basis = new HomogeneousBSplineSurface(2, 1, controls.Select((p, i) =>
                new HomogeneousPoint3d(p.OffsetFrom(default).Scale(-weights[i]), -weights[i])).ToArray(), arc.KnotsU, arc.KnotsV);
        }
        var offset = new OffsetSurface3d(basis, .5);
        const double radius = 1.5;
        var h = Math.Sqrt(.5);
        var curve = new BSplineCurve(2,
            [new(radius, 0, .25), new(radius, radius, .25), new(0, radius, .25), new(-radius, radius, .25), new(-radius, 0, .25)],
            [0, 0, 0, .5, .5, 1, 1, 1], [1, h, 1, h, 1]);
        ICurve2d uv = homogeneous
            ? new HomogeneousBSplineCurve2d(1, [new(new(0, -.25), -1), new(new(-1, -.25), -1)], [0, 0, 1, 1])
            : UvLine(new(0, .25), new(1, .25));
        await Assert.That(offset.TryCertifyLift(uv, curve, Unit, 1e-5, out var bound)).IsTrue();
        await Assert.That(bound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_prove_a_crease_lift_against_both_one_sided_offsets()
    {
        var offset = new OffsetSurface3d(Crease(), 1);
        var uv = UvLine(new(.4, .25), new(.6, .25));
        var rise = Math.Sqrt(.5);
        var reference = new BSplineCurve(1,
            [new(.4, .25, .4 + rise), new(.5, .25, .5 + rise), new(.6, .25, .4 + rise)], [0, 0, .5, 1, 1]);
        await Assert.That(offset.TryCertifyLift(uv, reference, Unit, .72, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(rise - 1e-13);
        await Assert.That(bound).IsLessThanOrEqualTo(.72);
        await Assert.That(offset.TryCertifyLift(uv, reference, Unit, .69, out _)).IsFalse();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_use_the_right_side_of_a_spline_break_at_the_end_of_the_requested_interval(bool uvBreak)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var offset = new OffsetSurface3d(plane, .25);
        double[] knots = [0, 0, .5, .5, 1, 1];
        ICurve2d uv = uvBreak
            ? new BSplineCurve2d(1, [new(0, 0), new(.5, 0), new(.5, .125), new(1, .125)], knots)
            : new Line2d(default, new(1, 0));
        ICurve3d curve = uvBreak
            ? new Line3d(new(0, 0, .25), new(1, 0, 0))
            : BSplineCurve.FromControlNet(1, [new(0, 0, .25), new(.5, 0, .25), new(.5, .125, .25), new(1, .125, .25)], knots);
        var interval = new ParameterInterval(0, .5);
        await Assert.That(offset.TryCertifyLift(uv, curve, interval, .124, out _)).IsFalse();
        await Assert.That(offset.TryCertifyLift(uv, curve, interval, .126, out var error)).IsTrue();
        await Assert.That(error).IsGreaterThanOrEqualTo(.125);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_lift_a_zero_offset_without_a_regular_basis_normal(bool constantDirection)
    {
        ISurface3d collapsed = constantDirection
            ? new HomogeneousBSplineSurface(1, 0, [new(default, 1), new(new(1, 0, 0), 1)], [0, 0, 1, 1], [0, 1])
            : new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 0, 0), new(1, 0, 0), new(1, 0, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var uv = UvLine(new(0, .5), new(1, .5));
        var line = new LineSegment3d(default, new(1, 0, 0));
        await Assert.That(new OffsetSurface3d(collapsed, 0).TryCertifyLift(uv, line, Unit, 1e-5, out _)).IsTrue();
        await Assert.That(new OffsetSurface3d(collapsed, .5).TryCertifyLift(uv, line, Unit, 1e-5, out _)).IsFalse();
    }

    [Test]
    public async Task Should_certify_the_clamped_portions_of_an_offset_lift()
    {
        var offset = new OffsetSurface3d(Parabola(), .4);
        var uv = UvLine(new(.5, -.5), new(.5, 1.5));
        var start = offset.Evaluate(.5, 0);
        var end = offset.Evaluate(.5, 1);
        var curve = new BSplineCurve(1, [start, start, end, end], [0, 0, .25, .75, 1, 1]);
        await Assert.That(offset.TryCertifyLift(uv, curve, Unit, 1e-5, out var bound)).IsTrue();
        await Assert.That(bound).IsLessThanOrEqualTo(1e-5);
    }

    [Test]
    public async Task Should_bound_offset_jets_and_knot_jumps_like_solidcore()
    {
        var native = await SolidCoreReference.ReadObservations("offset_lifts", "TEDTOOLKIT_OFFSET_LIFTS_REFERENCE");
        var parabola = OffsetSurfaceBox.Create(new(Parabola(), .4), default)!;
        IntervalTaylor u = (RoundedInterval).5;
        IntervalTaylor v = (RoundedInterval).25;
        u[1] = 1;
        await Assert.That(parabola.TryRead(new(u, v, default), out var curved, out _, out _, out _)).IsTrue();
        var row = native["curved-partials"];
        await Compare(curved.Read(0), row, 0);
        await Compare(curved.Read(1), row, 6);
        await Compare(curved.Read(2) * 2, row, 18);
        u[1] = 0;
        v[1] = 1;
        await Assert.That(parabola.TryRead(new(u, v, default), out var alongV, out _, out _, out _)).IsTrue();
        await Compare(alongV.Read(1), row, 12);
        await Compare(alongV.Read(2) * 2, row, 30);

        await CheckJump(Arc(), .5, .45, .55, new(.25, .25), "arc-jump");
        await CheckJump(Arc(), .5, .45, .55, new(.25, .25 + 1e-8), "arc-narrow-jump");
        await CheckJump(Crease(), 1, .4, .6, new(.25, .25), "crease-jump");
        await CheckJump(Crease().SwapUV(), -1, .4, .6, new(.25, .25), "crease-jump", swap: true);

        var crease = OffsetSurfaceBox.Create(new(Crease(), 1), default)!;
        u[0] = new(.4, .6);
        u[1] = new(-1, 1);
        v[1] = 0;
        await Assert.That(crease.TryRead(new(u, v, default), out _, out _, out _, out var jump)).IsTrue();
        await Assert.That(jump.HasValue).IsFalse();
        await Assert.That(native["nonmonotone"].Single()).IsEqualTo(1d);
        var zero = OffsetSurfaceBox.Create(new(Crease(), 0), default)!;
        await Assert.That(zero.TryRead(new(u, v, default), out _, out _, out _, out var noJump)).IsTrue();
        await Compare(noJump!.Value, native["zero-offset"], 0);

        async Task CheckJump(BSplineSurface surface, double distance, double lower, double upper, RoundedInterval transverse,
            string key, bool swap = false)
        {
            var box = OffsetSurfaceBox.Create(new(surface, distance), default)!;
            IntervalTaylor along = new RoundedInterval(lower, upper);
            along[1] = 1;
            var range = swap ? new IntervalTaylorVector(transverse, along, default) : new(along, transverse, default);
            await Assert.That(box.TryRead(range, out _, out _, out _, out var jump)).IsTrue();
            await Assert.That(jump.HasValue).IsTrue();
            await Compare(jump!.Value, native[key], 0, key == "arc-narrow-jump" ? 1e-6 : 2e-12);
        }
    }

    private static async Task Compare(PlanarBlendSpine.EnclosedVector actual, double[] expected, int start, double slack = 2e-12)
    {
        var components = new[] { actual.X, actual.Y, actual.Z };
        for (var i = 0; i < components.Length; i++)
        {
            await Assert.That(components[i].Low).IsEqualTo(expected[start + 2 * i]).Within(slack);
            await Assert.That(components[i].High).IsEqualTo(expected[start + 2 * i + 1]).Within(slack);
        }
    }

    private static BSplineCurve2d UvLine(Point2d start, Point2d end) => new(1, [start, end], [0, 0, 1, 1]);

    private static BSplineSurface Parabola() => new(2, 1,
        [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, .5), new(1, 1, .5)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Crease() => new(1, 1,
        [new(0, 0, 0), new(0, 1, 0), new(.5, 0, .5), new(.5, 1, .5), new(1, 0, 0), new(1, 1, 0)],
        [0, 0, .5, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Arc()
    {
        var h = Math.Sqrt(.5);
        return new(2, 1,
            [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1),
             new(-1, 1, 0), new(-1, 1, 1), new(-1, 0, 0), new(-1, 0, 1)],
            [0, 0, 0, .5, .5, 1, 1, 1], [0, 0, 1, 1], [1, 1, h, h, 1, 1, h, h, 1, 1]);
    }
}
