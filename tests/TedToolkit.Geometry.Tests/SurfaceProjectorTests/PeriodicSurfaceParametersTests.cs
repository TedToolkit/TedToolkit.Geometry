using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.SurfaceProjectorTests;

internal sealed class PeriodicSurfaceParametersTests
{
    [Test]
    public async Task Should_keep_the_axis_open_when_an_interior_control_weight_is_zero()
    {
        var expected = (await ReadNative())["ring-zero-weight"];
        var source = PeriodicEvaluationTests.Ring();
        var controls = Array.ConvertAll(source.ControlPoints.ToArray(), point => HomogeneousPoint3d.FromCartesian(point));
        controls[6] = controls[7] = default;
        var net = new HomogeneousBSplineSurface(2, 1, controls, source.KnotsU, source.KnotsV);
        var evaluator = new PeriodicSplineSurface3d(net).WithBoundaryContinuation();
        await Assert.That(evaluator.IsPeriodicU).IsEqualTo(expected[0] != 0);
        await Assert.That(evaluator.IsPeriodicV).IsEqualTo(expected[1] != 0);
        double[] parameters = [1.25, -.25, 3.6, double.BitIncrement(1), -1e-17];
        for (var i = 0; i < parameters.Length; i++)
        {
            var uv = evaluator.WrapParameters(parameters[i], .4);
            await Assert.That(uv.X).IsEqualTo(expected[i + 2]).Within(1e-13);
            await Assert.That(uv.Y).IsEqualTo(.4);
        }
        await CompareJet(evaluator.EvaluateWithDerivatives(.25, .4), expected, 7);
        await CompareJet(evaluator.EvaluateWithDerivatives(1.25, .4), expected, 16);
    }

    [Test]
    public async Task Should_resolve_half_period_ties_and_lift_multiple_periods()
    {
        var native = await ReadNative();
        var projector = new SurfaceProjector(PeriodicEvaluationTests.Ring());
        (double Parameter, double Reference)[] cases = [(.25, 1.75), (.75, .25), (.02, .98), (1.125, -2.975)];
        for (var i = 0; i < cases.Length; i++)
        {
            var closest = projector.LiftParametersNear(new(cases[i].Parameter, .4), new(cases[i].Reference, 10));
            await Assert.That(closest.X).IsEqualTo(native["ring-lifts"][i]).Within(1e-13);
            await Assert.That(closest.Y).IsEqualTo(.4);
        }
    }

    [Test]
    [Arguments(true, false, "torus-lift")]
    [Arguments(true, true, "torus-swapped-lift")]
    [Arguments(false, false, "cylinder-lift")]
    public async Task Should_lift_only_the_periodic_axes_of_a_revolution(bool closed, bool swap, string key)
    {
        var native = (await ReadNative())[key];
        ICurve3d profile = closed
            ? new BSplineCurve(2, [new(4, 0, 0), new(4, 0, 1), new(3, 0, 1), new(2, 0, 1), new(2, 0, 0),
                new(2, 0, -1), new(3, 0, -1), new(4, 0, -1), new(4, 0, 0)],
                [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [1, W, 1, W, 1, W, 1, W, 1])
            : new LineSegment3d(new(3, 0, 0), new(3, 0, 4));
        var surface = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1), Transform3d.Identity, !swap);
        Point2d coordinates = swap ? new(.1, .15) : new(.15, .1);
        Point2d hint = swap ? new(6.2, .95) : new(.95, 6.2);
        var lifted = new SurfaceProjector(surface).LiftParametersNear(coordinates, hint);
        await Assert.That(lifted.X).IsEqualTo(native[0]).Within(1e-13);
        await Assert.That(lifted.Y).IsEqualTo(native[1]).Within(1e-13);
        await Assert.That(surface.Evaluate(lifted.X, lifted.Y).OffsetFrom(surface.Evaluate(coordinates.X, coordinates.Y)).Length)
            .IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_lift_analytic_torus_axes_and_keep_affine_coordinates()
    {
        var torus = new TorusSurface3d(Frame3d.Identity, 3, 1);
        var projector = new SurfaceProjector(torus);
        var near = projector.LiftParametersNear(new(.1, 6.2), new(6.2, .1));
        await Assert.That(near.X).IsEqualTo(.1 + Math.Tau);
        await Assert.That(near.Y).IsEqualTo(6.2 - Math.Tau);
        await Assert.That(torus.Evaluate(near.X, near.Y).OffsetFrom(torus.Evaluate(.1, 6.2)).Length).IsLessThan(1e-12);
        var plane = new SurfaceProjector(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)));
        await Assert.That(plane.LiftParametersNear(new(2, 3), new(30, -40))).IsEqualTo(new Point2d(2, 3));
        await Assert.That(() => projector.LiftParametersNear(default, new(double.NaN, 0))).Throws<ArgumentException>();
    }

    private static async Task CompareJet((Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) jet,
        double[] native, int offset)
    {
        var point = new Point3d(native[offset], native[offset + 1], native[offset + 2]);
        var u = new Vector3d(native[offset + 3], native[offset + 4], native[offset + 5]);
        var v = new Vector3d(native[offset + 6], native[offset + 7], native[offset + 8]);
        await Assert.That(jet.Point.OffsetFrom(point).Length).IsLessThan(1e-10);
        await Assert.That(jet.DerivativeU.Subtract(u).Length).IsLessThan(1e-10);
        await Assert.That(jet.DerivativeV.Subtract(v).Length).IsLessThan(1e-10);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("periodic_surface_parameters", "TEDTOOLKIT_PERIODIC_SURFACE_PARAMETERS_REFERENCE");

    private static readonly double W = Math.Sqrt(.5);
}
