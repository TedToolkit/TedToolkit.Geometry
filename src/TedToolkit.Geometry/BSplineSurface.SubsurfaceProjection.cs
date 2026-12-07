// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_GetClosestPtOnSrf from NL_SrfGeom.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private (Point3d Point, Point2d Parameters) ProjectSubsurfacePoint(Point3d target, Point2d guess,
        Bounds2d domain, bool closedU, bool closedV)
    {
        var u = guess.X;
        var v = guess.Y;
        var uRange = domain.U;
        var vRange = domain.V;
        var escapesU = 0;
        var escapesV = 0;
        var bestDistance = double.PositiveInfinity;
        var best = (Point: default(Point3d), Parameters: guess);
        Span<Vector3d> partials = stackalloc Vector3d[5];
        for (var iteration = 0; iteration < 50; iteration++)
        {
            var point = EvaluateDerivatives(u, v, 2, partials);
            var gap = point.OffsetFrom(target);
            var distance = gap.Length;
            if (distance < bestDistance)
                (best, bestDistance) = ((point, new(u, v)), distance);
            if (distance <= SubsurfacePointTolerance)
                return best;

            var du = partials[2];
            var dv = partials[0];
            var speedU = du.Length;
            var speedV = dv.Length;
            if (!(speedU > 0 && double.IsFinite(speedU) && speedV > 0 && double.IsFinite(speedV)))
                throw new ArithmeticException("The subsurface point projection has a singular tangent.");
            var directionU = du.Divide(speedU);
            var directionV = dv.Divide(speedV);
            var f = gap.Dot(directionU);
            var g = gap.Dot(directionV);
            if (distance == bestDistance && Math.Abs(f) / (speedU * distance) <= SubsurfaceCosineTolerance &&
                Math.Abs(g) / (speedV * distance) <= SubsurfaceCosineTolerance)
                return best;

            var f1 = du.Dot(directionU);
            var g1 = dv.Dot(directionV);
            // Limit diagonal curvature terms that would step in the opposite direction from the target.
            var fu = f1 + Math.Max(-.5 * f1, gap.Dot(NormalizedPartial(directionU, speedU, partials[4])));
            var gv = g1 + Math.Max(-.5 * g1, gap.Dot(NormalizedPartial(directionV, speedV, partials[1])));
            var fv = dv.Dot(directionU) + gap.Dot(NormalizedPartial(directionU, speedU, partials[3]));
            var gu = du.Dot(directionV) + gap.Dot(NormalizedPartial(directionV, speedV, partials[3]));
            var determinant = fu * gv - fv * gu;
            var stepU = -(f * gv - fv * g) / determinant;
            var stepV = -(fu * g - f * gu) / determinant;
            if (!double.IsFinite(stepU) || !double.IsFinite(stepV))
                throw new ArithmeticException("The subsurface point projection cannot solve its local equations.");

            var nextU = ProjectSubsurfaceAxis(u + stepU, u, uRange, closedU, ref escapesU, out var clampedU);
            var nextV = ProjectSubsurfaceAxis(v + stepV, v, vRange, closedV, ref escapesV, out var clampedV);
            var boundaryU = u - f / fu;
            var boundaryV = v - g / gv;
            var varyU = clampedV && uRange.Min <= boundaryU && boundaryU <= uRange.Max;
            var varyV = clampedU && vRange.Min <= boundaryV && boundaryV <= vRange.Max;
            if (varyU || varyV)
            {
                var alternativeU = varyU ? boundaryU : nextU;
                var alternativeV = varyV ? boundaryV : nextV;
                if (Evaluate(alternativeU, alternativeV).OffsetFrom(target).Length <
                    Evaluate(nextU, nextV).OffsetFrom(target).Length)
                    (nextU, nextV) = (alternativeU, alternativeV);
            }

            var shift = du.Scale(nextU - u).Add(dv.Scale(nextV - v));
            if (shift.Length <= SubsurfacePointTolerance && distance == bestDistance)
                return best;
            (u, v) = (nextU, nextV);
        }
        throw new ArithmeticException("The subsurface point projection did not converge.");
    }

    private static Vector3d NormalizedPartial(Vector3d direction, double speed, Vector3d derivative) =>
        derivative.Subtract(direction.Scale(direction.Dot(derivative))).Divide(speed);

    private static Point2d ProjectSubsurfaceBoundary(BSplineCurve curve, Point2d target, double seed, double tolerance)
    {
        var interval = new ParameterInterval(0, 1);
        var closed = curve.Evaluate(0).OffsetFrom(curve.Evaluate(1)).Length <= SubsurfacePointTolerance;
        var parameter = seed;
        var escapes = 0;
        var bestDistance = double.PositiveInfinity;
        var best = target;
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        for (var iteration = 0; iteration < 50; iteration++)
        {
            var point = curve.EvaluateDerivatives(parameter, derivatives);
            var gap = point.OffsetFrom(new(target.X, target.Y, 0));
            var distance = gap.Length;
            if (distance < bestDistance)
                (best, bestDistance) = (new(point.X, point.Y), distance);
            if (distance <= tolerance)
                return best;
            var speed = derivatives[0].Length;
            var dot = gap.Dot(derivatives[0]);
            if (distance == bestDistance && Math.Abs(dot) <= SubsurfaceCosineTolerance * speed * distance)
                return best;
            var step = dot / (speed * speed + gap.Dot(derivatives[1]));
            if (!double.IsFinite(step))
                throw new ArithmeticException("The subsurface UV boundary projection is singular.");
            var next = ProjectSubsurfaceAxis(parameter - step, parameter, interval, closed, ref escapes, out _);
            if (Math.Abs(next - parameter) * speed <= tolerance && distance == bestDistance)
                return best;
            parameter = next;
        }
        throw new ArithmeticException("The subsurface UV boundary projection did not converge.");
    }

    private static double ProjectSubsurfaceAxis(double value, double previous, ParameterInterval domain, bool closed,
        ref int escapes, out bool clamped)
    {
        clamped = false;
        if (domain.Min <= value && value <= domain.Max)
        {
            escapes = 0;
            return value;
        }
        var bounded = Math.Clamp(value, domain.Min, domain.Max);
        if (!closed)
        {
            clamped = true;
            return bounded;
        }
        if (!(Math.Abs(value - bounded) < 100 * domain.Length))
        {
            if (escapes++ >= 2)
                throw new ArithmeticException("The subsurface point projection crossed too many periodic spans.");
            return previous;
        }
        escapes = 0;
        while (value < domain.Min)
            value += domain.Length;
        while (value > domain.Max)
            value -= domain.Length;
        return value;
    }
}
