// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the common support limit in blend_corner/separate_ends.rs::independent_separate_ends.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryProveIndependentPostFootFit(ReadOnlySpan<BrepEdgeRound> rounds, BrepBlendRunOutKind kind,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? retry,
        out (BrepEdgeId Edge, Point3d EdgeMidpoint, double FitSize) fit)
    {
        retry = null;
        fit = default;
        token.ThrowIfCancellationRequested();
        if (rounds.Length != 4 || kind is not (BrepBlendRunOutKind.Round or BrepBlendRunOutKind.Chamfer) ||
            !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        var asked = rounds[0].Radius;
        if (!(asked > tolerance && double.IsFinite(asked)))
            return false;

        try
        {
            if (!TryGroupIndependentPostFootPicks(rounds, asked, token, out var groups))
                return false;
            var size = double.PositiveInfinity;
            BrepEdgeId nominated = default;
            foreach (var pair in groups)
            {
                token.ThrowIfCancellationRequested();
                if (TryPreparePostFootSeparateEnds(pair[0], pair[1], tolerance, token, out var ordinary))
                {
                    // This pair supplies no width limit. Its original requested sweep must clear.
                    if (!TryCertifyPostFootEndCorridor(ordinary, tolerance, token, out _))
                        return false;
                    continue;
                }
                if (!TryPreparePostFootEndGeometry(pair[0], pair[1], tolerance, token, measureRimLimit: true,
                        out _, out var fitLimit) || fitLimit.Placed ||
                    !(fitLimit.Radius > tolerance && fitLimit.Radius < asked) ||
                    !(fitLimit.Edge == pair[0].Edge || fitLimit.Edge == pair[1].Edge))
                    return false;
                if (fitLimit.Radius < size)
                {
                    size = fitLimit.Radius;
                    nominated = fitLimit.Edge;
                }
            }
            if (!double.IsFinite(size))
                return false;

            var guide = GetEdge(nominated);
            var midpoint = guide.Curve.Evaluate(guide.Interval.Midpoint);
            if (!midpoint.IsFinite)
                return false;
            var proposed = rounds.ToArray();
            for (var i = 0; i < proposed.Length; i++)
                proposed[i] = new(proposed[i].Edge, size);
            if (!TryAssembleIndependentPostFootEnds(proposed, kind, tolerance, token, out retry, out _))
                return false;
            token.ThrowIfCancellationRequested();
            fit = (nominated, midpoint, size);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or
                                      KeyNotFoundException or NotSupportedException)
        {
            return false;
        }
    }
}
