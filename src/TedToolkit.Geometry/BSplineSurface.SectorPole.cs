// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the pole-direction samples and alignment solve in surface/surface/p7.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal Point2d RefineSectorPoleParameter(Point2d parameters, Vector3d direction, SurfaceSingularDirections singularity,
        CancellationToken cancellationToken)
    {
        if (!direction.TryNormalizeDirection(out var target))
            return parameters;
        var alongU = singularity == SurfaceSingularDirections.U;
        var bounds = ActiveSurfaceBounds;
        var axis = alongU ? bounds.U : bounds.V;
        var fixedAxis = alongU ? bounds.V : bounds.U;
        var fixedCoordinate = fixedAxis.Clamp(alongU ? parameters.Y : parameters.X);
        var seed = axis.Clamp(alongU ? parameters.X : parameters.Y);
        if (fixedCoordinate > fixedAxis.Midpoint)
            target = target.Scale(-1);

        var seedAlignment = Alignment(seed);
        if (seedAlignment >= 1 - 1e-13)
            return At(seed);
        var best = seed;
        var bestAlignment = seedAlignment;
        var near = seed;
        var nearAlignment = seedAlignment;
        for (var i = 0; i < 10; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var candidate = axis.Evaluate(.025 + .95 * i / 9);
            var alignment = Alignment(candidate);
            if (alignment > bestAlignment)
                (best, bestAlignment) = (candidate, alignment);
            if (alignment > nearAlignment - .04 && (alignment > nearAlignment + .04 ||
                   Math.Abs(candidate - seed) < Math.Abs(near - seed)))
                (near, nearAlignment) = (candidate, alignment);
        }
        if (bestAlignment < 0)
            return parameters;

        var solver = new LocalSolver1d(ReadAlignmentDerivative, maximumIterations: 24);
        if (FindMaximum(near) is { } preferred && Alignment(preferred) >= bestAlignment - .04)
            return At(preferred);
        return At(FindMaximum(best) ?? best);

        double? FindMaximum(double start)
        {
            var fit = solver.Solve(start, 1e-12, axis, desiredAccuracy: 2e-15);
            return fit.HasSolution && ReadAlignmentDerivative(fit.Parameter, false, out var sample) &&
                Math.Abs(sample.Value) <= 1e-10 && sample.Derivative <= 1e-12 ? fit.Parameter : null;
        }

        Point2d At(double coordinate) => alongU ? new(coordinate, fixedCoordinate) : new(fixedCoordinate, coordinate);

        double Alignment(double coordinate)
        {
            var uv = At(coordinate);
            var (_, du, dv) = EvaluateWithDerivatives(uv.X, uv.Y, SplineKnotSide.Left, SplineKnotSide.Left);
            return (alongU ? dv : du).TryNormalizeDirection(out var tangent) ? tangent.Dot(target) : -1;
        }

        bool ReadAlignmentDerivative(double coordinate, bool _, out LocalFunctionSample sample)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uv = At(coordinate);
            Span<Vector3d> partials = stackalloc Vector3d[9];
            EvaluateDerivatives(uv.X, uv.Y, 3, partials, SplineKnotSide.Left, SplineKnotSide.Left);
            var radial = partials[alongU ? 0 : 3];
            sample = default;
            if (!radial.TryGetLengthAndDirection(out var length, out var unit))
                return false;
            var first = partials[4].Divide(length);
            var second = partials[alongU ? 7 : 5].Divide(length);
            var alignment = unit.Dot(target);
            var rate = first.Dot(target);
            var speedRate = unit.Dot(first);
            var speedAcceleration = first.Dot(first) + unit.Dot(second) - 2 * speedRate * speedRate;
            var slope = rate - alignment * speedRate;
            var curvature = second.Dot(target) - (rate + slope) * speedRate - alignment * speedAcceleration;
            sample = new(slope, curvature);
            return double.IsFinite(slope) && double.IsFinite(curvature);
        }
    }
}
