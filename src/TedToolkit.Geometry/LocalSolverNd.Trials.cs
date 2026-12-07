// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the line search and boundary handling in SmLocalSolveNd::SolveIt, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class LocalSolverNd
{
    private static double BuildTrial(ReadOnlySpan<double> current, ReadOnlySpan<double> step, double scale, Span<double> trial)
    {
        var stepSize = 0.0;
        for (var i = 0; i < current.Length; i++)
        {
            var delta = scale * step[i];
            stepSize += Math.Abs(delta);
            trial[i] = current[i] + delta;
        }
        return stepSize;
    }

    private EvaluationPoint? EvaluateTrial(EvaluationPoint current, EvaluationPoint clamped, EvaluationPoint scaled,
        ReadOnlySpan<double> step, double scale, ReadOnlySpan<double> raw, Span<int> hits, out bool wasClamped)
    {
        wasClamped = false;
        if (_domain is null)
            raw.CopyTo(clamped.Parameters);
        else
            wasClamped = _domain.Clamp(raw, clamped.Parameters, hits);

        var firstSucceeded = TryEvaluate(clamped);
        if (!wasClamped || _domain is null)
            return firstSucceeded ? clamped : null;

        var boundaryScale = 1.0;
        for (var i = 0; i < raw.Length; i++)
        {
            var baseStep = raw[i] - current.Parameters[i];
            if (Math.Abs(baseStep) > EffectiveZero)
            {
                var ratio = (clamped.Parameters[i] - current.Parameters[i]) / baseStep;
                boundaryScale = Math.Min(boundaryScale, ratio);
            }
        }
        if (boundaryScale is > 0.0 and < 1.0 - EffectiveZero)
        {
            for (var i = 0; i < raw.Length; i++)
                scaled.Parameters[i] = current.Parameters[i] + boundaryScale * (scale * step[i]);
            _domain.Clamp(scaled.Parameters, scaled.Parameters, hits);
            if (TryEvaluate(scaled) && (!firstSucceeded || scaled.Residual < clamped.Residual))
                return scaled;
        }
        return firstSucceeded ? clamped : null;
    }

    private bool UpdateBoundaryHits(ReadOnlySpan<double> step, Span<int> pending, ref BoundaryHits counted)
    {
        var policy = _options.BoundaryPolicy;
        if (_domain is null || policy == LocalSystemBoundaryPolicy.Ignore)
            return false;

        var hitEveryCoordinate = true;
        for (var i = 0; i < pending.Length; i++)
        {
            if (pending[i] != 0)
            {
                pending[i] = 0;
                if (Math.Abs(step[i]) > 0.001 * _domain[i].Length)
                    counted.Total++;
            }
            else
            {
                hitEveryCoordinate = false;
                if (policy == LocalSystemBoundaryPolicy.AllCoordinates)
                    break;
            }
        }

        if (hitEveryCoordinate)
            counted.All++;
        return policy == LocalSystemBoundaryPolicy.TotalHits
            ? counted.Total > _options.MaximumTotalBoundaryHits
            : counted.All > 2;
    }
}
