// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the unconstrained knot distribution in NL_SrfFit.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static (double[] U, double[] V) SelectScatteredKnots(ReadOnlySpan<Point2d> parameters,
        ReadOnlySpan<double> weights, int countU, int countV, int degreeU, int degreeV,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV)
    {
        if (!knotsU.IsEmpty && !knotsV.IsEmpty)
            return (knotsU.ToArray(), knotsV.ToArray());

        var sortedU = knotsU.IsEmpty ? SortScatteredCoordinates(parameters, weights, useV: false) : [];
        var sortedV = knotsV.IsEmpty ? SortScatteredCoordinates(parameters, weights, useV: true) : [];
        var candidatesU = knotsU.IsEmpty ? BuildScatteredKnotCandidates(sortedU, countU - degreeU) : [GetDistinctKnots(knotsU)];
        var candidatesV = knotsV.IsEmpty ? BuildScatteredKnotCandidates(sortedV, countV - degreeV) : [GetDistinctKnots(knotsV)];
        var bestU = candidatesU[0];
        var bestV = candidatesV[0];
        if (candidatesU.Length > 1 && bestV.Length == 2)
            bestU = ChooseScatteredStrip(candidatesU, sortedU);
        else if (candidatesV.Length > 1 && bestU.Length == 2)
            bestV = ChooseScatteredStrip(candidatesV, sortedV);
        else if (candidatesU.Length > 1 || candidatesV.Length > 1)
            (bestU, bestV) = ChooseScatteredGrid(candidatesU, candidatesV, parameters);

        return (knotsU.IsEmpty ? ExpandScatteredKnots(bestU, degreeU) : knotsU.ToArray(),
            knotsV.IsEmpty ? ExpandScatteredKnots(bestV, degreeV) : knotsV.ToArray());
    }

    private static double[] SortScatteredCoordinates(ReadOnlySpan<Point2d> parameters,
        ReadOnlySpan<double> weights, bool useV)
    {
        var minimum = double.PositiveInfinity;
        var maximum = double.NegativeInfinity;
        var values = new double[parameters.Length];
        for (var i = 0; i < values.Length; i++)
        {
            var value = useV ? parameters[i].Y : parameters[i].X;
            values[i] = value;
            if (weights.IsEmpty || weights[i] != 0)
            {
                minimum = Math.Min(minimum, value);
                maximum = Math.Max(maximum, value);
            }
        }
        Array.Sort(values);
        var first = SearchScatteredKnots(values, minimum, upper: false);
        var last = SearchScatteredKnots(values, maximum, upper: true);
        return first == 0 && last == values.Length ? values : values.AsSpan(first, last - first).ToArray();
    }

    private static double[] GetDistinctKnots(ReadOnlySpan<double> knots)
    {
        var distinct = new List<double> { knots[0] };
        foreach (var knot in knots[1..])
            if (knot != distinct[^1])
                distinct.Add(knot);
        return distinct.ToArray();
    }

    private static double[] ExpandScatteredKnots(double[] boundaries, int degree)
    {
        var knots = new double[boundaries.Length + 2 * degree];
        knots.AsSpan(0, degree).Fill(boundaries[0]);
        boundaries.CopyTo(knots, degree);
        knots.AsSpan(knots.Length - degree).Fill(boundaries[^1]);
        return knots;
    }

    private static double[][] BuildScatteredKnotCandidates(double[] sorted, int spanCount)
    {
        var width = sorted[^1] - sorted[0];
        if (!(width > 0 && double.IsFinite(width)))
            throw new ArithmeticException("The inferred parameter domain needs a finite positive width in both axes.");
        if (spanCount == 1)
            return [[sorted[0], sorted[^1]]];

        return [
            BuildScatteredKnotCandidate(sorted, spanCount, averageGroups: false, smooth: false),
            BuildScatteredKnotCandidate(sorted, spanCount, averageGroups: true, smooth: false),
            BuildScatteredKnotCandidate(sorted, spanCount, averageGroups: false, smooth: true),
            BuildScatteredKnotCandidate(sorted, spanCount, averageGroups: true, smooth: true)
        ];
    }

    private static double[] BuildScatteredKnotCandidate(double[] sorted, int spanCount, bool averageGroups, bool smooth)
    {
        var boundaries = new double[spanCount + 1];
        boundaries[0] = sorted[0];
        boundaries[^1] = sorted[^1];
        var step = sorted.Length / (averageGroups ? spanCount - 1d : spanCount + 1d);
        var first = 0;
        for (var knot = 1; knot < spanCount; knot++)
        {
            var index = knot * step - (knot > spanCount / 2 ? 1 : 0);
            var lower = (int)Math.Floor(index);
            if (averageGroups)
            {
                var last = knot == spanCount - 1 ? sorted.Length - 1 : lower;
                if (last < first || last >= sorted.Length)
                    return FillUniformScatteredKnots(boundaries);
                var sum = sorted[first];
                for (var sample = first + 1; sample <= last; sample++)
                    sum += sorted[sample];
                boundaries[knot] = sum / (last - first + 1);
                first = last + 1;
            }
            else
            {
                if (lower < 0 || lower >= sorted.Length - 1)
                    return FillUniformScatteredKnots(boundaries);
                var fraction = index - lower;
                boundaries[knot] = (1 - fraction) * sorted[lower] + fraction * sorted[lower + 1];
            }
        }
        if (smooth)
            for (var pass = 0; pass < 2; pass++)
            {
                var previous = boundaries[0];
                for (var knot = 1; knot < spanCount; knot++)
                {
                    var unsmoothed = boundaries[knot];
                    boundaries[knot] = (previous + boundaries[knot + 1]) / 2;
                    previous = unsmoothed;
                }
            }
        var tolerance = (boundaries[^1] - boundaries[0]) * 1e-3;
        for (var span = 0; span < spanCount; span++)
        {
            var width = boundaries[span + 1] - boundaries[span];
            if (!(width > 0 && width >= tolerance))
                return FillUniformScatteredKnots(boundaries);
        }
        return boundaries;
    }

    private static double[] FillUniformScatteredKnots(double[] boundaries)
    {
        var step = (boundaries[^1] - boundaries[0]) / (boundaries.Length - 1);
        for (var i = 1; i < boundaries.Length; i++)
        {
            if (i < boundaries.Length - 1)
                boundaries[i] = boundaries[i - 1] + step;
            if (!(boundaries[i] > boundaries[i - 1]))
                throw new ArithmeticException("The parameter range cannot represent the requested knot spans.");
        }
        return boundaries;
    }

    private static double[] ChooseScatteredStrip(double[][] candidates, double[] sorted)
    {
        var selected = candidates[0];
        var best = double.PositiveInfinity;
        foreach (var candidate in candidates)
        {
            var minimumWidth = double.PositiveInfinity;
            var maximumWidth = 0d;
            var minimumCount = int.MaxValue;
            var maximumCount = 0;
            for (var span = 0; span < candidate.Length - 1; span++)
            {
                var width = candidate[span + 1] - candidate[span];
                var count = SearchScatteredKnots(sorted, candidate[span + 1], upper: true) -
                    SearchScatteredKnots(sorted, candidate[span], upper: false);
                minimumWidth = Math.Min(minimumWidth, width);
                maximumWidth = Math.Max(maximumWidth, width);
                minimumCount = Math.Min(minimumCount, count);
                maximumCount = Math.Max(maximumCount, count);
            }
            var widthRatio = maximumWidth / minimumWidth;
            var countRatio = minimumCount == 0 ? 100 : maximumCount / minimumCount;
            var score = 100 * widthRatio + countRatio + 10 * Math.Max(widthRatio, countRatio);
            if (score < best)
                (selected, best) = (candidate, score);
        }
        return selected;
    }

    private static (double[] U, double[] V) ChooseScatteredGrid(double[][] candidatesU, double[][] candidatesV,
        ReadOnlySpan<Point2d> parameters)
    {
        var bestU = candidatesU[0];
        var bestV = candidatesV[0];
        var spansV = bestV.Length - 1;
        var cells = new int[(bestU.Length - 1) * spansV];
        var bestMinimum = -1;
        var bestMinimumCount = 0;
        var bestMaximum = parameters.Length;
        foreach (var u in candidatesU)
            foreach (var v in candidatesV)
            {
                cells.AsSpan().Clear();
                foreach (var sample in parameters)
                {
                    var firstU = Math.Max(0, SearchScatteredKnots(u, sample.X, upper: false) - 1);
                    var lastU = Math.Min(u.Length - 2, SearchScatteredKnots(u, sample.X, upper: true) - 1);
                    var firstV = Math.Max(0, SearchScatteredKnots(v, sample.Y, upper: false) - 1);
                    var lastV = Math.Min(v.Length - 2, SearchScatteredKnots(v, sample.Y, upper: true) - 1);
                    for (var i = firstU; i <= lastU; i++)
                        for (var j = firstV; j <= lastV; j++)
                            cells[i * spansV + j]++;
                }
                var minimum = int.MaxValue;
                var maximum = 0;
                var minimumCount = 0;
                foreach (var count in cells)
                {
                    maximum = Math.Max(maximum, count);
                    if (count < minimum)
                        (minimum, minimumCount) = (count, 1);
                    else if (count == minimum)
                        minimumCount++;
                }
                if (minimum > bestMinimum || minimum == bestMinimum &&
                    (minimumCount < bestMinimumCount || minimumCount == bestMinimumCount && maximum < bestMaximum))
                    (bestU, bestV, bestMinimum, bestMinimumCount, bestMaximum) =
                        (u, v, minimum, minimumCount, maximum);
            }
        return (bestU, bestV);
    }

    private static int SearchScatteredKnots(ReadOnlySpan<double> sorted, double value, bool upper)
    {
        var first = 0;
        var last = sorted.Length;
        while (first < last)
        {
            var middle = first + (last - first) / 2;
            if (sorted[middle] < value || upper && sorted[middle] == value)
                first = middle + 1;
            else
                last = middle;
        }
        return first;
    }
}
