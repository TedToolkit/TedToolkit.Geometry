// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts end-span extraction and weight refinement in SolidCore's curve/curve/turning.rs.

namespace TedToolkit.Geometry;

internal static partial class CertifiedCurveSegments
{
    private static bool AppendContinuedSpline(RoundedSplineControl[] controls, ReadOnlySpan<double> knots, int degree,
        ParameterInterval range, List<RoundedSplineControl[]> nets, CancellationToken cancellationToken)
    {
        if (controls.Any(point => !(point.Weight.Low > 0)))
            return false;
        var start = knots[degree];
        var end = knots[controls.Length];
        if (range.Min < start && !AppendExterior(controls, knots, degree, start, range.Min, Math.Min(range.Max, start),
                SplineKnotSide.Right, nets, cancellationToken))
            return false;
        var min = Math.Max(range.Min, start);
        var max = Math.Min(range.Max, end);
        if (min <= max)
        {
            if (!AppendSpline(controls, knots, degree, new(min, max), 0, nets, SplineKnotSide.Right) ||
                min < max && !AppendSpline(controls, knots, degree, new(max), 0, nets, SplineKnotSide.Right))
                return false;
        }
        return range.Max <= end || AppendExterior(controls, knots, degree, end, Math.Max(end, range.Min), range.Max,
            SplineKnotSide.Left, nets, cancellationToken);
    }

    private static bool AppendExterior(RoundedSplineControl[] controls, ReadOnlySpan<double> knots, int degree,
        double endpoint, double min, double max, SplineKnotSide side, List<RoundedSplineControl[]> nets,
        CancellationToken cancellationToken)
    {
        var span = SplineBasis.FindSpan(knots, degree, endpoint, side);
        var arguments = new double[degree];
        var work = new RoundedSplineControl[degree + 1];
        var bridgeMin = Math.Min(endpoint, min);
        var bridgeMax = Math.Max(endpoint, max);
        if (bridgeMin != min || bridgeMax != max)
        {
            // Check the intervening continuation for a pole even when the requested range is wholly exterior.
            var bridge = ExtractSpan(controls, knots, span, bridgeMin, bridgeMax, arguments, work);
            if (!AppendPositiveContinuation(bridge, nets: null, cancellationToken))
                return false;
        }

        var exterior = ExtractSpan(controls, knots, span, min, max, arguments, work);
        return AppendPositiveContinuation(exterior, nets, cancellationToken);
    }

    private static bool AppendPositiveContinuation(RoundedSplineControl[] controls, List<RoundedSplineControl[]>? nets,
        CancellationToken cancellationToken)
    {
        const int maxNodes = 1 << 20;
        const int maxDepth = 200;
        var pending = new Stack<(RoundedSplineControl[] Controls, int Depth)>();
        pending.Push((controls, 0));
        var count = 0;
        while (pending.TryPop(out var piece))
        {
            if ((count++ & 1023) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            if (count > maxNodes || piece.Controls.Any(point => !point.Weight.IsFinite) ||
                piece.Controls[0].Weight.Low <= 0 || piece.Controls[^1].Weight.Low <= 0)
                return false;
            if (piece.Controls.All(point => point.Weight.Low > 0))
            {
                nets?.Add(piece.Controls);
                continue;
            }
            if (piece.Depth >= maxDepth)
                return false;
            var (first, second) = BSplineSurface.BisectControlGrid(piece.Controls, piece.Controls.Length - 1, 0, alongU: true);
            pending.Push((second, piece.Depth + 1));
            pending.Push((first, piece.Depth + 1));
        }
        return true;
    }
}
