namespace TedToolkit.Geometry.Tests;

internal sealed class SurfacePlanPartialsTests
{
    private static readonly Vector3d Sentinel = new(-777, -888, -999);
    private static readonly Bounds2d Unit = new(new Point2d(0, 0), new Point2d(1, 1));

    [Test]
    public async Task Should_compare_every_affine_rational_and_periodic_partial_through_order_four()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var plane = new PlanarSurface3d(new(1, 2, 3), new(2, 1, -1), new(-1, 3, 2));
        var derivatives = Enumerable.Repeat(Sentinel, 15).ToArray();
        var point = plane.EvaluateDerivatives(-.7, 1.1, 4, derivatives);
        await CheckPartials(native["plan-partials-plane"], point, derivatives, 1e-12);
        await CheckEvaluationPlan(plane, new(-.7, 1.1), native["plan-partials-plane"], 1e-12);
        await Assert.That(derivatives[^1]).IsEqualTo(Sentinel);

        var rational = RationalSurface();
        point = rational.EvaluateDerivatives(.37, .61, 4, derivatives);
        await CheckPartials(native["plan-partials-rational"], point, derivatives, 3e-10);
        await CheckEvaluationPlan(rational, new(.37, .61), native["plan-partials-rational"], 3e-10);
        var homogeneous = ToHomogeneous(rational);
        point = homogeneous.EvaluateDerivatives(.37, .61, 4, derivatives);
        await CheckPartials(native["plan-partials-rational"], point, derivatives, 3e-10);
        await CheckEvaluationPlan(homogeneous, new(.37, .61), native["plan-partials-rational"], 3e-10);
        var periodic = new PeriodicSplineSurface3d(homogeneous).WithPeriodicAxes(true, false);
        point = periodic.EvaluateDerivatives(1.37, .61, 4, derivatives);
        await CheckPartials(native["plan-partials-periodic"], point, derivatives, 3e-10);
        await CheckEvaluationPlan(periodic, new(1.37, .61), native["plan-partials-periodic"], 3e-10);
        await Assert.That(derivatives[^1]).IsEqualTo(Sentinel);
    }

    [Test]
    [Arguments(true, "revolved")]
    [Arguments(false, "swapped")]
    public async Task Should_compare_mixed_revolution_partials_after_an_affine_placement_and_swap(bool profileFirst, string key)
    {
        var profile = RationalProfile();
        var placement = Transform3d.FromColumnVectorMatrix([-2, .2, 0, 1, 0, 1.5, -.3, 2, .1, 0, 2, 3, 0, 0, 0, 1]);
        var surface = new PlacedRevolutionSurface3d(profile, new(.5, -.25, .8), new(0, 0, 4), placement, profileFirst);
        var derivatives = Enumerable.Repeat(Sentinel, 15).ToArray();
        var u = profileFirst ? .7 : .61;
        var v = profileFirst ? .61 : .7;
        var point = surface.EvaluateDerivatives(u, v, 4, derivatives);
        var native = await LoftCircleMatchingTests.ReadNative();
        await CheckPartials(native[$"plan-partials-{key}"], point, derivatives, 3e-11);
        await CheckEvaluationPlan(surface, new(u, v), native[$"plan-partials-{key}"], 3e-11);
        var first = surface.EvaluateWithDerivatives(u, v);
        await Assert.That(derivatives[4].Subtract(first.DerivativeU).Length).IsLessThan(2e-13);
        await Assert.That(derivatives[0].Subtract(first.DerivativeV).Length).IsLessThan(2e-13);
        await Assert.That(derivatives[^1]).IsEqualTo(Sentinel);

        var curve = new Vector3d[4];
        point = profile.EvaluateDerivatives(.7, curve);
        await CheckPartials(native["plan-partials-curve"], point, curve, 2e-12);
        point = profile.ToHomogeneousCurve().EvaluateDerivatives(.7, curve);
        await CheckPartials(native["plan-partials-curve"], point, curve, 2e-12);
    }

    private static async Task CheckEvaluationPlan(ISurface3d surface, Point2d parameters, double[] native, double tolerance)
    {
        var plan = SurfaceEvaluationPlan.Create(surface, Unit);
        var found = plan.TryEvaluateSecondDerivatives(parameters, out var jet);
        await Assert.That(found).IsTrue();
        await Assert.That(jet.Position.OffsetFrom(new(native[0], native[1], native[2])).Length).IsLessThan(tolerance);
        await Check(1, jet.DerivativeV);
        await Check(2, jet.DerivativeVV);
        await Check(5, jet.DerivativeU);
        await Check(6, jet.DerivativeUV);
        await Check(9, jet.DerivativeUU);

        async Task Check(int index, Vector3d value)
        {
            var first = 3 * index;
            await Assert.That(value.Subtract(new(native[first], native[first + 1], native[first + 2])).Length).IsLessThan(tolerance);
        }
    }

    [Test]
    public async Task Should_compare_the_rational_parameter_line_and_scale_derivatives_in_parameter_units()
    {
        var surface = RationalSurface();
        var direction = new Vector2d(.8, -.45);
        await Assert.That(surface.TryEvaluateParameterLineJet(.37, .61, direction, out var line)).IsTrue();
        var native = await LoftCircleMatchingTests.ReadNative();
        await CheckLine(native["plan-partials-line"], line);
        await Assert.That(line.Position.OffsetFrom(surface.Evaluate(.37, .61)).Length).IsLessThan(2e-13);
        var homogeneous = ToHomogeneous(surface);
        await Assert.That(homogeneous.TryEvaluateParameterLineJet(.37, .61, new(-1.6, .9), out var reversed)).IsTrue();
        await Assert.That(reversed.FirstDerivative.Subtract(line.FirstDerivative.Scale(-2)).Length).IsLessThan(3e-12);
        await Assert.That(reversed.SecondDerivative.Subtract(line.SecondDerivative.Scale(4)).Length).IsLessThan(3e-12);
        await Assert.That(reversed.ThirdDerivative.GetValueOrDefault().Subtract(line.ThirdDerivative.GetValueOrDefault().Scale(-8)).Length)
            .IsLessThan(2e-11);
    }

    [Test]
    public async Task Should_use_in_domain_end_spans_or_an_explicit_interior_side_and_refuse_closed_or_singular_inputs()
    {
        var surface = new BSplineSurface(1, 1,
            [new(-1, 0, 0), new(-1, 1, 0), default, new(0, 1, 0), new(2, 0, 0), new(2, 1, 0)],
            [-1, -1, 0, 1, 1], [0, 0, 1, 1]);
        var direction = new Vector2d(1, -1);
        var native = await LoftCircleMatchingTests.ReadNative();
        await Assert.That(native["plan-partials-line-refusals"].All(flag => flag == 1)).IsTrue();
        await Assert.That(surface.TryEvaluateParameterLineJet(-1, 0, direction, out var left)).IsTrue();
        await Assert.That(surface.TryEvaluateParameterLineJet(1, 0, direction, out var right)).IsTrue();
        await CheckLine(native["plan-partials-line-left"], left);
        await CheckLine(native["plan-partials-line-right"], right);
        await Assert.That(surface.TryEvaluateParameterLineJet(0, 0, direction, out _)).IsFalse();
        await Assert.That(surface.TryEvaluateParameterLineJet(0, 0, direction, out left, sideU: SplineKnotSide.Left)).IsTrue();
        await Assert.That(surface.TryEvaluateParameterLineJet(0, 0, direction, out right, sideU: SplineKnotSide.Right)).IsTrue();
        await CheckLine(native["plan-partials-line-left"], left);
        await CheckLine(native["plan-partials-line-right"], right);
        var open = new PeriodicSplineSurface3d(surface).WithBoundaryContinuation();
        await Assert.That(open.TryEvaluateParameterLineJet(-1.01, 0, direction, out _)).IsFalse();
        await Assert.That(open.TryEvaluateParameterLineJet(-1, 0, new(1e200, -1), out var large)).IsTrue();
        await Assert.That(large.FirstDerivative.X).IsEqualTo(1e200);
        await Assert.That(large.SecondDerivative).IsEqualTo(default(Vector3d));
        await Assert.That(open.WithPeriodicAxes(true, false).TryEvaluateParameterLineJet(.3, .4, direction, out _)).IsFalse();
        var pole = new HomogeneousBSplineSurface(1, 1,
            [new(new(1, 0, 0), 1), new(new(1, 1, 0), 1), new(new(1, 0, 0), -1), new(new(1, -1, 0), -1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(pole.TryEvaluateParameterLineJet(.5, .5, new(1, 0), out _)).IsFalse();
    }

    [Test]
    public async Task Should_preserve_the_one_sided_revolution_profile_and_wrap_a_closed_profile()
    {
        var line = new BSplineCurve(1, [new(2, 0, -1), new(2, 0, 0), new(2, 0, 3)], [-1, -1, 0, 1, 1]);
        var surface = new PlacedRevolutionSurface3d(line, default, new(0, 0, 1), default, profileParameterFirst: true);
        var values = new Vector3d[14];
        surface.EvaluateDerivatives(0, .5, 4, values, SplineKnotSide.Left);
        await Assert.That(values[4]).IsEqualTo(new Vector3d(0, 0, 1));
        surface.EvaluateDerivatives(0, .5, 4, values, SplineKnotSide.Right);
        await Assert.That(values[4]).IsEqualTo(new Vector3d(0, 0, 3));
        var circle = new Circle3d(default, 2);
        var closed = new PlacedRevolutionSurface3d(circle, default, new(0, 0, 1), default, profileParameterFirst: true);
        var first = closed.EvaluateDerivatives(.25, .5, 4, values);
        var wrapped = new Vector3d[14];
        var second = closed.EvaluateDerivatives(Math.Tau + .25, .5, 4, wrapped);
        await Assert.That(first.OffsetFrom(second).Length).IsLessThan(2e-13);
        for (var i = 0; i < values.Length; i++)
            await Assert.That(values[i].Subtract(wrapped[i]).Length).IsLessThan(2e-13);
    }

    private static BSplineCurve RationalProfile() => new(2, [new(2, 0, 1), new(.9, .2, 1.5), new(3, 1, 4)],
        [-2, -2, -2, 3, 3, 3], [1, .68, 1]);

    private static BSplineSurface RationalSurface()
    {
        var controls = new Point3d[12];
        var weights = new double[12];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 3; j++)
            {
                controls[3 * i + j] = new(i + .2 * j, j - .1 * i, .3 * i * i + .12 * j * j * j - .22 * i * j);
                weights[3 * i + j] = 1 + .2 * i + .13 * j * j + .07 * i * j;
            }
        return new(3, 2, controls, [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 0, 1, 1, 1], weights);
    }

    private static HomogeneousBSplineSurface ToHomogeneous(BSplineSurface surface)
    {
        var controls = new HomogeneousPoint3d[surface.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = HomogeneousPoint3d.FromCartesian(surface.ControlPoints[i], surface.Weights[i]);
        return new(surface.DegreeU, surface.DegreeV, controls, surface.KnotsU, surface.KnotsV);
    }

    private static async Task CheckPartials(double[] expected, Point3d point, Vector3d[] derivatives, double tolerance)
    {
        await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 0)).Length).IsLessThan(tolerance);
        for (var i = 0; i < expected.Length / 3 - 1; i++)
            await Assert.That(derivatives[i].Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 3 * (i + 1))).Length)
                .IsLessThan(tolerance);
    }

    private static async Task CheckLine(double[] expected, CurveDerivatives3d jet)
    {
        await Assert.That(jet.FirstDerivative.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 0)).Length).IsLessThan(2e-11);
        await Assert.That(jet.SecondDerivative.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 3)).Length).IsLessThan(2e-11);
        await Assert.That(jet.ThirdDerivative.HasValue).IsTrue();
        await Assert.That(jet.ThirdDerivative.GetValueOrDefault().Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 6)).Length)
            .IsLessThan(2e-11);
    }
}
