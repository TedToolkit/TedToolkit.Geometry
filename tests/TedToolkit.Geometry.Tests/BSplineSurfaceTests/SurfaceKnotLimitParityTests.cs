// Adapts SolidCore's surface_drop_lib/p3.rs #29195 crossing tests. See NOTICE.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class SurfaceKnotLimitParityTests
{
    [Test]
    [Arguments(false, false, 1d)]
    [Arguments(true, false, 1d)]
    [Arguments(false, true, 1d)]
    [Arguments(false, false, 20d)]
    public async Task Should_keep_the_source_knot_without_splitting_off_a_sub_pole_crossing(bool trim, bool reverse, double stretch)
    {
        // Pin #29195. In UV the distance to the line crossing is sqrt(2) * 2e-7.
        // Stretching the support in Y makes the spatial chord exceed 1e-6 without changing UV.
        const double knot = 2.500002;
        var sourceKnot = Clock(knot);
        var crossing = Clock(2.5);
        var surface = ShearedPlane(stretch);
        Point3d Source(double t) => new(1.35 - .05 * t, stretch * (.2 + .1 * t), 1e-7);
        double Clock(double t) => reverse ? 3 - t : t;
        var edge = new BSplineCurve(1, [Source(Clock(0)), Source(knot), Source(Clock(3))],
            [0, 0, sourceKnot, 3, 3]);
        var trace = (trim ? surface.DropAndTrimCurve(edge, 1e-6) : surface.DropCurve(edge, 1e-6)).Single().Trace;
        var trimCurve = trace.ParameterCurve;
        var knots = trimCurve.Knots.ToArray();
        await Assert.That(trimCurve.Degree).IsEqualTo(3);
        await Assert.That(knots.Contains(sourceKnot)).IsTrue();
        await Assert.That(knots.Any(t => Math.Abs(t - crossing) < 1e-6)).IsFalse();

        // Each flushed cubic has a distinct first and last pair of poles.
        var controls = trimCurve.ControlPoints.ToArray();
        for (var i = 0; i + 3 < controls.Length; i += 3)
        {
            await Assert.That(controls[i].OffsetFrom(controls[i + 1]).Length).IsGreaterThan(1e-6);
            await Assert.That(controls[i + 3].OffsetFrom(controls[i + 2]).Length).IsGreaterThan(1e-6);
        }

        var largest = 0d;
        for (var i = 0; i <= 2000; i++)
        {
            var t = i * .0015;
            var gap = trace.Evaluate(t).OffsetFrom(edge.Evaluate(t)).Length;
            largest = Math.Max(largest, gap);
        }
        await Assert.That(largest).IsLessThanOrEqualTo(1e-6);
        await Assert.That(trace.Evaluate(crossing).OffsetFrom(Source(2.5)).Length).IsLessThanOrEqualTo(1e-6);
    }

    [Test]
    [Arguments(.1)]
    [Arguments(.000008)]
    public async Task Should_split_a_resolved_corner_when_the_uv_chord_exceeds_the_pole_limit(double delta)
    {
        // In the smaller case each coordinate moves only 8e-7. The two-dimensional chord exceeds 1e-6.
        var knot = 2.5 + delta;
        var edge = new BSplineCurve(1, [Source(0), Source(knot), Source(3)], [0, 0, knot, 3, 3]);
        var trace = ShearedPlane(1).DropCurve(edge, 1e-6).Single().Trace;
        var joint = trace.ParameterCurve.Knots.ToArray().MinBy(t => Math.Abs(t - 2.5));
        await Assert.That(joint).IsEqualTo(2.5).Within(1e-9);
        var left = trace.ParameterCurve.EvaluateWithDerivative(joint, SplineKnotSide.Left);
        var right = trace.ParameterCurve.EvaluateWithDerivative(joint, SplineKnotSide.Right);
        await Assert.That(left.Point.X).IsEqualTo(1d).Within(1e-9);
        await Assert.That(left.Derivative.X).IsEqualTo(-.1 / 3).Within(1e-8);
        await Assert.That(right.Derivative.X).IsEqualTo(-.1).Within(1e-8);

        static Point3d Source(double t) => new(1.35 - .05 * t, .2 + .1 * t, 1e-7);
    }

    private static BSplineSurface ShearedPlane(double stretch)
    {
        double[] x = [0, 1d / 3, 2d / 3, 1, 2, 3, 4];
        var points = new Point3d[14];
        for (var i = 0; i < x.Length; i++)
        {
            points[2 * i] = new(x[i], 0, 0);
            points[2 * i + 1] = new(x[i] + 1, 2 * stretch, 0);
        }
        return new(3, 1, points, [0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2], [0, 0, 2, 2]);
    }
}
