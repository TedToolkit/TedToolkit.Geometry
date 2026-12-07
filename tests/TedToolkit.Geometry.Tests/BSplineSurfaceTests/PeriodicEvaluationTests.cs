using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class PeriodicEvaluationTests
{
    private static readonly Point2d[] Around = [new(2, 0), new(2, 2), new(-2, 2), new(-2, -2), new(2, -2), new(2, 0)];
    private static ReadOnlySpan<double> StandardKnots => [0, 0, 0, .25, .5, .75, 1, 1, 1];
    private static ReadOnlySpan<double> AxialKnots => [0, 0, 1, 1];

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_continue_both_open_axes_for_position_and_first_partials(bool homogeneous)
    {
        var native = (await ReadNative())["end-span-first"];
        var surface = QuarterCylinder(homogeneous).WithBoundaryContinuation();
        Point2d[] sites = [new(.4, 1 + 1e-15), new(1 + 1e-6, .5), new(-.25, 1.5), new(1.2, -.3)];
        for (var i = 0; i < sites.Length; i++)
        {
            var q = sites[i];
            await CompareContinued(surface, native, i, q);
            var (point, du, dv) = surface.EvaluateWithDerivatives(q.X, q.Y);
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(2).Within(1e-12);
            await Assert.That(point.Z).IsEqualTo(3 * q.Y).Within(1e-12);
            await Near(dv, new(0, 0, 3));
            await Assert.That(du.Dot(new Vector3d(point.X, point.Y, 0))).IsEqualTo(0).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_snap_rounding_for_higher_partials_and_reject_farther_queries()
    {
        var native = (await ReadNative())["end-span-higher"];
        var surface = QuarterCylinder(homogeneous: false).WithBoundaryContinuation();
        var atEnd = new Vector3d[14];
        var justPast = new Vector3d[14];
        var end = surface.EvaluateDerivatives(.4, 1, 4, atEnd);
        var snapped = surface.EvaluateDerivatives(.4, 1 + 1e-15, 4, justPast);
        await Assert.That(snapped == end && atEnd.SequenceEqual(justPast)).IsEqualTo(native[0] == 1);

        Action pastV = () => surface.EvaluateDerivatives(.4, 1 + 1e-6, 2, justPast);
        Action pastU = () => surface.EvaluateDerivatives(1 + 1e-6, .5, 4, justPast);
        await Assert.That(native[1]).IsEqualTo(0);
        await Assert.That(native[2]).IsEqualTo(0);
        await Assert.That(pastV).Throws<ArgumentOutOfRangeException>();
        await Assert.That(pastU).Throws<ArgumentOutOfRangeException>();
        Action bounded = () => surface.WithBoundaryContinuation(false).Evaluate(.4, 1 + 1e-15);
        await Assert.That(bounded).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_honor_authored_axes_and_continue_an_unclamped_end_span()
    {
        var native = await ReadNative();
        var open = new PeriodicSplineSurface3d(Ring("outer-once")).WithBoundaryContinuation().WithPeriodicAxes(false, false);
        var closed = new PeriodicSplineSurface3d(Ring("ends-apart")).WithPeriodicAxes(true, false);
        foreach (var (surface, key) in new[] { (open, "forced-open"), (closed, "forced-closed") })
        {
            var row = native[key];
            await Assert.That(surface.IsPeriodicU).IsEqualTo(row[0] == 1);
            await Assert.That(surface.IsPeriodicV).IsEqualTo(row[1] == 1);
            await Assert.That(surface.WrapParameters(1.25, 2)).IsEqualTo(new Point2d(row[2], row[3]));
        }
        await CompareContinued(open, native["unclamped-end-span"], 0, new(1.25, .5));
        await CompareContinued(open, native["unclamped-end-span"], 1, new(-.3, -.25));
        await Assert.That(closed.Evaluate(1.25, .5)).IsEqualTo(closed.Evaluate(.25, .5));
        var openProjector = new SurfaceProjector(open);
        var closedProjector = new SurfaceProjector(closed);
        await Assert.That(openProjector.LiftParametersNear(new(.02, .5), new(.98, .5)).X).IsEqualTo(.02);
        await Assert.That(closedProjector.LiftParametersNear(new(.02, .5), new(.98, .5)).X).IsEqualTo(1.02);
    }

    [Test]
    public async Task Should_preserve_constant_controls_far_outside_and_refuse_a_zero_weight()
    {
        Point3d[] points = [new(2, 0, 5), new(2, 1, 5), new(2, 0, 5), new(2, 1, 5)];
        var constant = new PeriodicSplineSurface3d(new BSplineSurface(1, 1, points, AxialKnots, AxialKnots))
            .WithPeriodicAxes(false, false).WithBoundaryContinuation();
        var q = constant.EvaluateWithDerivatives(double.MaxValue, .25);
        await Assert.That(q.Point).IsEqualTo(new Point3d(2, .25, 5));
        await Assert.That(q.DerivativeU).IsEqualTo(default(Vector3d));
        await Assert.That(q.DerivativeV).IsEqualTo(new Vector3d(0, 1, 0));

        // Its continued weight is 1 + u and has an exact root at u = -1.
        var signed = new HomogeneousBSplineSurface(1, 1,
            [new(new(0, 0, 0), 1), new(new(0, 1, 0), 1), new(new(2, 0, 0), 2), new(new(2, 2, 0), 2)],
            AxialKnots, AxialKnots);
        var rational = new PeriodicSplineSurface3d(signed).WithBoundaryContinuation();
        Action zeroWeight = () => rational.Evaluate(-1, .25);
        await Assert.That(zeroWeight).Throws<ArithmeticException>();
        await Assert.That(rational.Evaluate(-.5, .25)).IsEqualTo(new Point3d(-2, .25, 0));
    }

    [Test]
    public async Task Should_replay_the_native_periodic_surface_and_preserve_each_endpoint()
    {
        var native = (await ReadNative())["closed-ring"];
        var spline = Ring();
        var surface = new PeriodicSplineSurface3d(spline);
        double[] samples = [1.25, -.25, 3.6, 1, double.BitIncrement(1), -1e-17];
        for (var i = 0; i < samples.Length; i++)
            await ComparePartials(surface, native, i, new(samples[i], .4));

        await Assert.That(surface.WrapParameters(1, .4)).IsEqualTo(new Point2d(1, .4));
        await Assert.That(surface.WrapParameters(double.BitIncrement(1), .4)).IsEqualTo(new Point2d(1, .4));
        await Assert.That(surface.WrapParameters(-1e-17, .4)).IsEqualTo(new Point2d(0, .4));
        var wrapped = surface.EvaluateWithDerivatives(1.25, .4);
        var same = spline.EvaluateWithDerivatives(.25, .4);
        await Assert.That(wrapped).IsEqualTo(same);
        Action outsideOpenAxis = () => surface.Evaluate(1.25, 2);
        Action outsideUnwrappedSpline = () => spline.Evaluate(1.25, .4);
        await Assert.That(outsideOpenAxis).Throws<ArgumentOutOfRangeException>();
        await Assert.That(outsideUnwrappedSpline).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments("closed-only-u")]
    [Arguments("outer-once")]
    [Arguments("ends-apart")]
    [Arguments("weights-differ")]
    [Arguments("unclamped")]
    public async Task Should_infer_periods_only_from_clamped_matching_end_rows(string fixture)
    {
        var native = (await ReadNative())[fixture];
        var surface = new PeriodicSplineSurface3d(Ring(fixture));
        await Assert.That(surface.IsPeriodicU).IsEqualTo(native[0] == 1);
        await Assert.That(surface.IsPeriodicV).IsEqualTo(native[1] == 1);
        await Assert.That(surface.WrapParameters(1.25, 2)).IsEqualTo(new Point2d(native[2], native[3]));
    }

    [Test]
    public async Task Should_wrap_independent_periods_on_both_axes()
    {
        ReadOnlySpan<double> uKnots = [2, 2, 2, 3, 3, 3];
        ReadOnlySpan<double> vKnots = [-6, -6, -6, -4, -4, -4];
        Point3d[] net = [default, new(0, 1, 0), default, new(1, 0, 0), new(1, 1, 1), new(1, 0, 0),
            default, new(0, 1, 0), default];
        var surface = new PeriodicSplineSurface3d(new BSplineSurface(2, 2, net, uKnots, vKnots));
        await Assert.That(surface.IsPeriodicU).IsTrue();
        await Assert.That(surface.IsPeriodicV).IsTrue();
        await Assert.That(surface.WrapParameters(4.25, -9.25)).IsEqualTo(new Point2d(2.25, -5.25));
        var p = surface.Evaluate(4.25, -9.25);
        const double x = 2 * .25 * .75;
        const double y = 2 * .375 * .625;
        await Near(p.OffsetFrom(default), new(x, y, x * y));
    }

    [Test]
    public async Task Should_wrap_signed_rational_partials_through_order_four()
    {
        var native = await ReadNative();
        var aroundWeights = new[] { 1d, -.1, 1.2, 1.5, .75, 1 };
        var net = new HomogeneousPoint3d[12];
        for (var i = 0; i < Around.Length; i++)
            for (var j = 0; j < 2; j++)
                net[i * 2 + j] = HomogeneousPoint3d.FromCartesian(new(Around[i].X, Around[i].Y, 3 * j), aroundWeights[i]);
        var spline = new HomogeneousBSplineSurface(2, 1, net, StandardKnots, AxialKnots);
        var periodic = new PeriodicSplineSurface3d(spline);
        await Assert.That(periodic.IsPeriodicU).IsEqualTo(native["signed-period"][0] == 1);
        await Assert.That(periodic.IsPeriodicV).IsFalse();
        Point2d[] samples = [new(1.125, .36), new(-.37, .65), new(2.832, .91)];
        for (var sample = 0; sample < samples.Length; sample++)
        {
            var q = samples[sample];
            await ComparePartials(periodic, native["signed-ring"], sample, q);
            var derivatives = new Vector3d[15];
            derivatives[^1] = new(5, 6, 7);
            var p = periodic.EvaluateDerivatives(q.X, q.Y, 4, derivatives);
            await Assert.That(p.Z).IsEqualTo(3 * q.Y).Within(1e-12);
            await Near(derivatives[0], new(0, 0, 3));
            for (var i = 1; i < 4; i++)
                await Near(derivatives[i], default);
            await Assert.That(derivatives[^1]).IsEqualTo(new Vector3d(5, 6, 7));
        }
    }

    [Test]
    public async Task Should_project_across_a_seam_and_round_trip_the_source_net()
    {
        var native = (await ReadNative())["seam-projection"];
        var surface = new PeriodicSplineSurface3d(Ring());
        var record = JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(surface));
        var reconstructed = (BSplineSurface)SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(record)!);
        var periodic = new PeriodicSplineSurface3d(reconstructed);
        var target = new Point3d(native[2], native[3], native[4]);
        var projection = new SurfaceProjector(periodic);
        await Assert.That(projection.TryProject(target, out var at, 1e-9, new(.98, .5))).IsTrue();
        await Assert.That(at.Parameters.X).IsEqualTo(periodic.WrapParameters(native[0], native[1]).X).Within(1e-9);
        await Assert.That(projection.LiftParametersNear(at.Parameters, new(.98, .5)).X).IsEqualTo(native[0]).Within(1e-9);
        await Assert.That(at.Parameters.Y).IsEqualTo(native[1]).Within(1e-9);
        await Near(at.Point.OffsetFrom(target), default);
        await Near(periodic.Evaluate(1.02, .5).OffsetFrom(target), default);
    }

    [Test]
    public async Task Should_use_wrapped_coordinates_for_collapse_and_directional_normals()
    {
        var native = (await ReadNative())["periodic-pole"];
        var ring = Ring();
        var net = ring.ControlPoints.ToArray();
        for (var i = 0; i < net.Length; i += 2)
            net[i] = default;
        var surface = new PeriodicSplineSurface3d(new BSplineSurface(2, 1, net, StandardKnots, AxialKnots));
        await Assert.That(surface.TryClassifyCollapsedIsocurves(1.2, 0, out var axes)).IsTrue();
        await Assert.That(axes).IsEqualTo(SurfaceSingularDirections.U);
        await Assert.That(surface.TryEvaluateNormalAlong(1.2, 0, new(0, 1), out var normal, out var order)).IsTrue();
        await Assert.That((double)order).IsEqualTo(native[0]);
        await Near(normal, new(native[1], native[2], native[3]));
    }

    internal static BSplineSurface Ring(string variant = "closed-only-u")
    {
        var points = new Point3d[12];
        var weights = new double[12];
        for (var i = 0; i < Around.Length; i++)
            for (var j = 0; j < 2; j++)
            {
                var last = i == 5;
                points[i * 2 + j] = new(Around[i].X, Around[i].Y + (last && variant == "ends-apart" ? 1e-6 : 0), 3 * j);
                weights[i * 2 + j] = last && variant == "weights-differ" ? 1 + 1e-6 : 1;
            }
        ReadOnlySpan<double> knots = variant switch
        {
            "outer-once" => [-.25, 0, 0, .25, .5, .75, 1, 1, 1.25],
            "unclamped" => [-.5, -.25, 0, .25, .5, .75, 1, 1.25, 1.5],
            _ => StandardKnots,
        };
        return BSplineSurface.CreateUnclamped(2, 1, points, knots, AxialKnots, variant == "weights-differ" ? weights : []);
    }

    private static async Task ComparePartials(PeriodicSplineSurface3d surface, double[] native, int sample, Point2d q)
    {
        var offset = sample * 47;
        var uv = surface.WrapParameters(q.X, q.Y);
        await Assert.That(uv.X).IsEqualTo(native[offset]).Within(1e-14);
        await Assert.That(uv.Y).IsEqualTo(native[offset + 1]).Within(1e-14);
        var derivatives = new Vector3d[14];
        var point = surface.EvaluateDerivatives(q.X, q.Y, 4, derivatives);
        await Near(point.OffsetFrom(default), Read(native, offset + 2));
        await Near(surface.Evaluate(q.X, q.Y).OffsetFrom(point), default);
        for (var i = 0; i < derivatives.Length; i++)
            await Near(derivatives[i], Read(native, offset + 5 + i * 3));

        static Vector3d Read(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);
    }

    private static PeriodicSplineSurface3d QuarterCylinder(bool homogeneous)
    {
        ReadOnlySpan<double> knots = [0, 0, 0, 1, 1, 1];
        Point3d[] points = [new(2, 0, 0), new(2, 0, 3), new(2, 2, 0), new(2, 2, 3), new(0, 2, 0), new(0, 2, 3)];
        var w = Math.Sqrt(.5);
        double[] weights = [1, 1, w, w, 1, 1];
        if (!homogeneous)
            return new(new BSplineSurface(2, 1, points, knots, AxialKnots, weights));
        var net = new HomogeneousPoint3d[points.Length];
        for (var i = 0; i < net.Length; i++)
            net[i] = HomogeneousPoint3d.FromCartesian(points[i], weights[i]);
        return new(new HomogeneousBSplineSurface(2, 1, net, knots, AxialKnots));
    }

    private static async Task CompareContinued(PeriodicSplineSurface3d surface, double[] native, int sample, Point2d q)
    {
        var offset = sample * 9;
        var (point, du, dv) = surface.EvaluateWithDerivatives(q.X, q.Y);
        await Near(point.OffsetFrom(default), new(native[offset], native[offset + 1], native[offset + 2]));
        await Near(du, new(native[offset + 3], native[offset + 4], native[offset + 5]));
        await Near(dv, new(native[offset + 6], native[offset + 7], native[offset + 8]));
        await Near(surface.Evaluate(q.X, q.Y).OffsetFrom(point), default);
        var terms = new Vector3d[2];
        await Near(surface.EvaluateDerivatives(q.X, q.Y, 1, terms).OffsetFrom(point), default);
        await Assert.That(terms[0]).IsEqualTo(dv);
        await Assert.That(terms[1]).IsEqualTo(du);
    }

    private static async Task Near(Vector3d actual, Vector3d expected) =>
        await Assert.That(actual.Subtract(expected).Length).IsLessThan(1e-9 * Math.Max(1, expected.Length));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("periodic_surfaces", "TEDTOOLKIT_PERIODIC_SURFACES_SOLIDCORE_REFERENCE");
}
