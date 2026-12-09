// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts resolvable in solidcore-step/src/topology.rs.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const double SplineEdgeKnotResolution = 1e-12;
    private const double SplineEdgeRoundoff = 2.220446049250313e-16;

    private static BSplineCurve ResolveSplineEdgeKnotClock(ulong id, BSplineCurve spline)
    {
        var knots = spline.Knots;
        var speed = ReadSplineEdgeSpeedBound(spline);
        if (!double.IsFinite(speed))
            throw new StepGeometryException(id, "The spline edge parameter is too fast to rescale.");

        var largestKnot = Math.Max(Math.Abs(knots[0]), Math.Abs(knots[^1]));
        var projectionWidth = 1e-15 * (1 + largestKnot);
        var shortestEdge = .5 * MinimumImportTolerance;
        if (shortestEdge / speed - projectionWidth > SplineEdgeKnotResolution)
            return spline;

        var exponent = Math.Max(0, Math.ILogB(speed));
        if (Math.ScaleB(1, exponent) < speed)
            exponent++;
        if (exponent > 1023)
            throw new StepGeometryException(id, "The spline edge parameter is too fast to rescale.");

        // Translate only when the subtraction loses no bits. Scaling by a power of two
        // then preserves the curve point for point and retains the knot multiplicities.
        var first = knots[0];
        foreach (var knot in knots)
        {
            var shifted = knot - first;
            var back = shifted - knot;
            if ((knot - (shifted - back)) + (-first - back) == 0)
                continue;
            first = 0;
            break;
        }

        var scaled = new double[knots.Length];
        for (var i = 0; i < scaled.Length; i++)
        {
            var shifted = knots[i] - first;
            var mapped = Math.ScaleB(shifted, exponent);
            if (!double.IsFinite(mapped) || Math.ScaleB(mapped, -exponent) != shifted)
                throw new StepGeometryException(id, "The rescaled spline edge knots exceed the finite parameter range.");
            scaled[i] = mapped;
        }

        if (!double.IsFinite(scaled[^1] - scaled[0]))
            throw new StepGeometryException(id, "The rescaled spline edge interval exceeds the finite parameter range.");
        return BSplineCurve.FromControlNet(spline.Degree, spline.ControlPoints, scaled, spline.Weights);
    }

    private static double ReadSplineEdgeSpeedBound(BSplineCurve spline)
    {
        var degree = spline.Degree;
        var knots = spline.Knots;
        var points = spline.ControlPoints;
        var weights = spline.Weights;
        var speed = 0d;
        for (var i = 0; i < points.Length - 1; i++)
        {
            var lower = knots[i + 1];
            var upper = knots[i + degree + 1];
            if (upper <= lower)
                continue;

            var term = weights.IsEmpty
                ? degree * points[i + 1].OffsetFrom(points[i]).Length / (upper - lower)
                : ReadRationalSplineEdgeSpeed(points, weights, degree, i, lower, upper);
            speed = Math.Max(speed, term);
        }
        return speed * (1 + 16 * SplineEdgeRoundoff);
    }

    private static double ReadRationalSplineEdgeSpeed(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        int degree, int index, double lower, double upper)
    {
        // Each derivative term sees only its local control hull. Keep the sum of
        // its two weights and the reciprocal of the least weight in scaled
        // arithmetic, so a common weight factor cannot overflow the bound.
        var first = Math.Max(0, index + 1 - degree);
        var last = Math.Min(points.Length - 1, index + degree);
        var bounds = Bounds3d.Empty;
        var least = double.PositiveInfinity;
        for (var i = first; i <= last; i++)
        {
            bounds = bounds.Include(points[i]);
            least = Math.Min(least, weights[i]);
        }

        var min = ScaledVector3d.From(bounds.Min.OffsetFrom(default));
        var max = ScaledVector3d.From(bounds.Max.OffsetFrom(default));
        var diagonal = max.Subtract(min).Length;
        var sum = ScaledNumber.From(weights[index]).Add(ScaledNumber.From(weights[index + 1]));
        var span = ScaledNumber.From(upper).Subtract(ScaledNumber.From(lower));
        return ScaledNumber.From(degree).Multiply(sum).Multiply(diagonal.Divide(ScaledNumber.From(least))).Divide(span).ToDouble();
    }
}
