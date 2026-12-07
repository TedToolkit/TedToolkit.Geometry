// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class SurfaceKnotTraceTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_drop_a_smooth_spatial_line_with_one_sided_uv_tangents(bool sourceKnot, bool trim)
    {
        var reference = await SolidCoreReference.ReadObservations("surface_knot_traces", "TEDTOOLKIT_SURFACE_KNOT_TRACES_REFERENCE");
        var expected = reference[sourceKnot ? "drop-two-spans" : "drop-one-span"];
        var surface = ShearedPlane();
        var curve = sourceKnot
            ? new BSplineCurve(1, [Source(0), Source(2.5), Source(3)], [0, 0, 2.5, 3, 3])
            : new BSplineCurve(1, [Source(0), Source(3)], [0, 0, 3, 3]);
        var result = trim ? surface.DropAndTrimCurve(curve, 1e-6) : surface.DropCurve(curve, 1e-6);

        await Assert.That(result.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result[0].MaximumSampledDeviation).IsLessThanOrEqualTo(1e-6);
        var trace = result[0].Trace;
        var uv = trace.ParameterCurve;
        var joint = uv.Knots.ToArray().MinBy(t => Math.Abs(t - 2.5));
        await Close(joint, 2.5, 2e-10);
        await Close(joint, expected[2], 1e-6);
        var left = uv.EvaluateWithDerivative(joint, SplineKnotSide.Left);
        var right = uv.EvaluateWithDerivative(joint, SplineKnotSide.Right);
        await Close(left.Point.X, expected[3]);
        await Close(left.Point.Y, expected[4], 1e-6);
        await Close(left.Derivative.X, expected[5]);
        await Close(left.Derivative.Y, expected[6]);
        await Close(right.Derivative.X, expected[7]);
        await Close(right.Derivative.Y, expected[8]);
        var arriving = trace.EvaluateWithDerivative(joint, SplineKnotSide.Left).Derivative;
        var leaving = trace.EvaluateWithDerivative(joint, SplineKnotSide.Right).Derivative;
        await Close(arriving.Subtract(leaving).Length, 0);

        for (var i = 0; i <= 80; i++)
        {
            var t = 3 * i / 80d;
            var target = Source(t);
            var projected = trace.Evaluate(t);
            await Close(projected.OffsetFrom(new(target.X, target.Y, 0)).Length, 0, 1e-9);
        }
    }

    [Test]
    public async Task Should_drop_in_the_other_parameter_direction_with_reversed_travel()
    {
        var surface = ShearedPlane().SwapUV();
        var source = new BSplineCurve(1, [Source(3), Source(0)], [0, 0, 3, 3]);
        var trace = surface.DropCurve(source, 1e-6).Single().Trace.ParameterCurve;
        var joint = trace.Knots.ToArray().MinBy(t => Math.Abs(t - .5));
        await Close(joint, .5, 2e-10);
        var left = trace.EvaluateWithDerivative(joint, SplineKnotSide.Left);
        var right = trace.EvaluateWithDerivative(joint, SplineKnotSide.Right);
        await Close(left.Point.Y, 1);
        await Close(left.Derivative.Y, .2);
        await Close(right.Derivative.Y, .2 / 3);
    }

    [Test]
    public async Task Should_keep_both_one_sided_rates_at_a_shared_knot_crossing()
    {
        Point3d[] net =
        [
            new(0, 0, 0), new(0, 1, 0), new(0, 4, 0),
            new(1, 0, 0), new(1, 1, 0), new(1, 4, 0),
            new(3, 0, 0), new(3, 1, 0), new(3, 4, 0),
        ];
        double[] knots = [0, 0, 1, 2, 2];
        var surface = new BSplineSurface(1, 1, net, knots, knots);
        var source = new BSplineCurve(1, [new(.375, .5, 1e-7), new(1.375, 1.3, 1e-7)], [0, 0, 1, 1]);
        var trace = surface.DropCurve(source, 1e-6).Single().Trace;
        var joint = trace.ParameterCurve.Knots.ToArray().MinBy(t => Math.Abs(t - .625));
        await Close(joint, .625, 2e-10);
        var arriving = trace.ParameterCurve.EvaluateWithDerivative(joint, SplineKnotSide.Left);
        var leaving = trace.ParameterCurve.EvaluateWithDerivative(joint, SplineKnotSide.Right);
        await Close(arriving.Point.X, 1);
        await Close(arriving.Point.Y, 1);
        await Close(arriving.Derivative.X, 1);
        await Close(arriving.Derivative.Y, .8);
        await Close(leaving.Derivative.X, .5);
        await Close(leaving.Derivative.Y, .8 / 3);
    }

    [Test]
    [Arguments("lift-roof")]
    [Arguments("lift-roof-treeless")]
    public async Task Should_lift_over_a_true_crease_as_pinned_rust_does(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("surface_knot_traces", "TEDTOOLKIT_SURFACE_KNOT_TRACES_REFERENCE");
        var expected = observations[name];
        var roof = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 1), new(1, 1, 1), new(2, 0, 0), new(2, 1, 0)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var uv = new BSplineCurve(1, [new(.1, .2, 0), new(.9, .8, 0)], [0, 0, 1, 1]);
        var (curve, deviation) = roof.LiftCurve(uv, 1e-6);
        await Close(deviation, expected[0], 1e-6);
        for (var i = 0; i < 5; i++)
        {
            var at = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, i / 4d));
            var offset = 1 + 3 * i;
            var native = new Point3d(expected[offset], expected[offset + 1], expected[offset + 2]);
            await Close(at.OffsetFrom(native).Length, 0, 1e-6);
        }
        for (var i = 0; i <= 1000; i++)
        {
            var p = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, i / 1000d));
            await Close(p.Z, 1 - Math.Abs(p.X - 1), 1e-6);
        }
    }

    private static Point3d Source(double t) => new(1.6 + .05 * t, .2 + .5 * t, 1e-7);

    private static BSplineSurface ShearedPlane()
    {
        double[] x = [0, 1d / 3, 2d / 3, 1, 2, 3, 4];
        var net = new Point3d[14];
        for (var i = 0; i < x.Length; i++)
        {
            net[2 * i] = new(x[i], 0, 0);
            net[2 * i + 1] = new(x[i] + 1, 2, 0);
        }
        return new(3, 1, net, [0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2], [0, 0, 2, 2]);
    }

    private static async Task Close(double actual, double expected, double tolerance = 1e-9) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance)
            .Because($"expected {expected:R}, observed {actual:R}");
}
