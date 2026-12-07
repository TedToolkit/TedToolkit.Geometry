namespace TedToolkit.Geometry.Tests.OffsetSurfaceTests;

internal sealed class NestedLiftTests
{
    private static readonly CylinderSurface3d Cylinder = new(Frame3d.Identity, 5);
    private static readonly ParameterInterval Angles = new(.31, .91);
    private static readonly Line2d CylinderChart = new(new(0, .4), new(1, 0));

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_two_solidcore_nested_offset_conventions(bool inverted)
    {
        var native = await ReadNative();
        var distance = inverted ? -6 : .4;
        var outer = inverted ? .5 : .15;
        var nested = Nest(Cylinder, distance, outer);
        var flattened = new OffsetSurface3d(Cylinder, distance + outer);
        var step = native[inverted ? "inverted-step" : "regular-step"];
        var kernel = native[inverted ? "inverted-kernel" : "regular-kernel"];
        var stepValue = Probe(nested, step[0]);
        await Match(stepValue.Read(0), step, 1, 2e-6);
        var kernelValue = Probe(flattened, kernel[0]);
        await Match(kernelValue.Read(0), kernel, 1, 2e-10);
        await Match(kernelValue.Read(1), kernel, 4, 1e-8);
        await Match(kernelValue.Read(2) * 2, kernel, 7, 1e-7);

        var radius = inverted ? -1.5 : 5.55;
        var arc = Arc(radius);
        await Assert.That(nested.TryCertifyLift(CylinderChart, arc, Angles, 1e-7, out var error)).IsTrue();
        await Assert.That(error).IsLessThanOrEqualTo(1e-7);
        if (inverted)
        {
            var kernelArc = Arc(-.5);
            await Assert.That(flattened.TryCertifyLift(CylinderChart, kernelArc, Angles, 1e-7, out _)).IsTrue();
            await Assert.That(nested.TryCertifyLift(CylinderChart, kernelArc, Angles, 1e-7, out _)).IsFalse();
            var u = .31 + .6 * step[0];
            var v = .4 + .25 * step[0];
            await Assert.That(nested.Evaluate(u, v).OffsetFrom(flattened.Evaluate(u, v)).Length).IsEqualTo(1).Within(1e-12);
        }
        else
        {
            await Match(stepValue.Read(1), kernel, 4, 1e-8);
            await Match(stepValue.Read(2) * 2, kernel, 7, 1e-7);
        }
    }

    [Test]
    public async Task Should_require_a_regular_intermediate_surface_for_a_nonzero_outer_offset()
    {
        var native = (await ReadNative())["collapsed-kernel"];
        var flattened = new OffsetSurface3d(Cylinder, -4.5);
        await Match(Probe(flattened, native[0]).Read(0), native, 1, 2e-10);
        var collapsed = Nest(Cylinder, -5, 0);
        ICurve3d axisPoint = new Line3d(new(0, 0, .4), default);
        await Assert.That(collapsed.TryCertifyLift(CylinderChart, axisPoint, Angles, 1e-7, out _)).IsTrue();
        var invalid = Nest(Cylinder, -5, .5);
        await Assert.That(invalid.TryCertifyLift(CylinderChart, Arc(.5), Angles, 10, out _)).IsFalse();
        Action evaluate = () => invalid.Evaluate(0, .4);
        await Assert.That(evaluate).Throws<ArithmeticException>();
    }

    [Test]
    [Arguments("spline")]
    [Arguments("homogeneous")]
    [Arguments("revolved-angle-first")]
    [Arguments("revolved-profile-first")]
    [Arguments("extrusion")]
    public async Task Should_certify_inverted_inner_offsets_on_supported_basis_charts(string kind)
    {
        if (kind is "spline" or "homogeneous")
        {
            var h = Math.Sqrt(.5);
            double[] weights = [1, 1, h, h, 1, 1];
            double[] angularKnots = [0, 0, 0, 1, 1, 1];
            Point3d[] points = [new(5, 0, 0), new(5, 0, 1), new(5, 5, 0), new(5, 5, 1), new(0, 5, 0), new(0, 5, 1)];
            ISurface3d spline = kind == "spline"
                ? new BSplineSurface(2, 1, points, angularKnots, [0, 0, 1, 1], weights)
                : new HomogeneousBSplineSurface(2, 1, points.Select((p, i) =>
                    new HomogeneousPoint3d(p.OffsetFrom(default).Scale(-weights[i]), -weights[i])).ToArray(),
                    angularKnots, [0, 0, 1, 1]);
            var candidate = new BSplineCurve(2, [new(-1.5, 0, .4), new(-1.5, -1.5, .4), new(0, -1.5, .4)],
                angularKnots, [1, h, 1]);
            var offset = Nest(spline, -6, .5);
            await Assert.That(offset.TryCertifyLift(CylinderChart, candidate, new(.2, .8), 1e-6, out _)).IsTrue();
            return;
        }

        var profileFirst = kind == "revolved-profile-first";
        ISurface3d basis = kind == "extrusion"
            ? new LinearExtrusionSurface3d(new Circle3d(Frame3d.Identity, 5), new(0, 0, 1))
            : new PlacedRevolutionSurface3d(new Line3d(new(5, 0, 0), new(0, 0, 1)), default, new(0, 0, 1), default,
                profileFirst);
        var oriented = Nest(basis, profileFirst ? 6 : -6, profileFirst ? -.5 : .5);
        var uv = profileFirst ? new Line2d(new(.4, 0), new(0, 1)) : CylinderChart;
        await Assert.That(oriented.TryCertifyLift(uv, Arc(-1.5), Angles, 1e-7, out _)).IsTrue();
    }

    [Test]
    public async Task Should_recompute_the_sign_at_every_nonzero_layer()
    {
        var basis = Nest(Cylinder, -6, -2);
        var separated = new OffsetSurface3d(new OffsetSurface3d(basis, 0), .5);
        await Assert.That(separated.TryCertifyLift(CylinderChart, Arc(1.5), Angles, 1e-7, out _)).IsTrue();
    }

    [Test]
    public async Task Should_enclose_the_outer_offset_jump_at_a_continuous_tangent_with_discontinuous_curvature()
    {
        var basis = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.25, 0, 0), new(.25, 1, 0), new(.75, 0, 0), new(.75, 1, 0),
             new(1, 0, .25), new(1, 1, .25)], [0, 0, 0, .5, 1, 1, 1], [0, 0, 1, 1]);
        var nested = Nest(basis, 1, .2);
        var box = OffsetSurfaceBox.Create(nested, default)!;
        IntervalTaylor u = new RoundedInterval(.499, .501);
        u[1] = 1;
        await Assert.That(box.TryRead(new(u, (RoundedInterval).25, default), out _, out var single, out _, out var jump)).IsTrue();
        await Assert.That(single).IsFalse();
        await Assert.That(jump!.Value.Z.High).IsGreaterThanOrEqualTo(.4 - 1e-13);
        await Assert.That(jump.Value.Z.High).IsLessThan(.401);

        var uv = new Line2d(new(0, .25), new(1, 0));
        var middle = new Line3d(new(0, .25, 1), new(1, 0, 0));
        var interval = new ParameterInterval(.475, .525);
        await Assert.That(nested.TryCertifyLift(uv, middle, interval, .23, out var error)).IsTrue();
        await Assert.That(error).IsGreaterThanOrEqualTo(.4 / 2 - 1e-13);
        await Assert.That(nested.TryCertifyLift(uv, middle, interval, .19, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_lift_that_crosses_a_singular_intermediate_offset()
    {
        var profile = new Parabola3d(Frame3d.Identity, .5, new(-1, 1));
        var basis = new LinearExtrusionSurface3d(profile, new(0, 0, 1));
        var offset = Nest(basis, 2, .2);
        var uv = new Line2d(new(0, .25), new(1, 0));
        var middle = new Line3d(new(0, 0, .25), new(1, 0, 0));
        await Assert.That(offset.TryCertifyLift(uv, middle, new(0, .2), 10, out _)).IsTrue();
        await Assert.That(offset.TryCertifyLift(uv, middle, new(.8, 1), 10, out _)).IsTrue();
        await Assert.That(offset.TryCertifyLift(uv, middle, new(0, 1), 10, out _)).IsFalse();
    }

    private static OffsetSurface3d Nest(ISurface3d basis, double inner, double outer) =>
        new(new OffsetSurface3d(basis, inner), outer);

    private static CircularArc3d Arc(double signedRadius)
    {
        var frame = signedRadius < 0 ? Frame3d.Identity.Rotate(new(0, 0, 1), Math.PI) : Frame3d.Identity;
        var circle = new Circle3d(frame.Translate(new(0, 0, .4)), Math.Abs(signedRadius));
        return new(circle, Angles.Min, Angles.Max);
    }

    private static IntervalTaylorVector Probe(OffsetSurface3d offset, double parameter)
    {
        IntervalTaylor t = (RoundedInterval)parameter;
        t[1] = 1;
        var uv = new IntervalTaylorVector((RoundedInterval).31 + t * .6, (RoundedInterval).4 + t * .25, default);
        var box = OffsetSurfaceBox.Create(offset, default)!;
        if (!box.TryRead(uv, out var value, out _, out _, out _))
            throw new InvalidOperationException("The probe did not enclose a regular offset.");
        return value;
    }

    private static async Task Match(PlanarBlendSpine.EnclosedVector actual, double[] reference, int start, double tolerance)
    {
        var components = new[] { actual.X, actual.Y, actual.Z };
        for (var i = 0; i < 3; i++)
        {
            await Assert.That(components[i].Low).IsEqualTo(reference[start + i]).Within(tolerance);
            await Assert.That(components[i].High).IsEqualTo(reference[start + i]).Within(tolerance);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("nested_offset_lifts", "TEDTOOLKIT_NESTED_OFFSET_LIFTS_REFERENCE");
}
