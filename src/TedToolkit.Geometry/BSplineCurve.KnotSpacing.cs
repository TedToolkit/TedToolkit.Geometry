// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::DampenKnotSpacing in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Limits the width ratio of consecutive nonempty knot spans by inserting their midpoints.</summary>
    /// <param name="maximumSpanRatio">The upper bound, at least one, on the larger width divided by the smaller. Positive infinity leaves the knots unchanged.</param>
    /// <param name="multiplicity">The number of copies of each new knot, from zero through the curve degree plus one.</param>
    /// <returns>The refined curve, or this instance if no knots are inserted.</returns>
    /// <remarks>
    /// The degree, active domain, and parameterized geometry are preserved. Existing repeated knots
    /// contribute one span boundary each. Outer knots of an unclamped curve remain outside the subdivision.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The ratio or multiplicity is invalid.</exception>
    /// <exception cref="ArithmeticException">The bound requires a midpoint or knot count that cannot be represented.</exception>
    public BSplineCurve DampenKnotSpacing(double maximumSpanRatio, int multiplicity = 1)
    {
        if (!(maximumSpanRatio >= 1))
            throw new ArgumentOutOfRangeException(nameof(maximumSpanRatio));
        ArgumentOutOfRangeException.ThrowIfNegative(multiplicity);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(multiplicity, Degree + 1);
        if (multiplicity == 0 || double.IsPositiveInfinity(maximumSpanRatio))
            return this;

        var knots = new LinkedList<(double Parameter, bool Inserted)>();
        knots.AddFirst((DomainStart, false));
        for (var i = Degree + 1; i <= _controlPoints.Length; i++)
            if (_knots[i] != _knots[i - 1])
                knots.AddLast((_knots[i], false));

        var maximumInsertions = (Array.MaxLength - _knots.Length) / multiplicity;
        if (maximumSpanRatio < 2)
            CheckKnotSpacingCapacity(knots, maximumSpanRatio, maximumInsertions);

        var inserted = 0;
        int previousCount;
        do
        {
            previousCount = inserted;
            for (var left = knots.First; left?.Next is { } right; left = left.Next)
            {
                var start = left.Value.Parameter;
                var end = right.Value.Parameter;
                var width = end - start;
                var exceedsPrevious = left.Previous is { } previous && width / (start - previous.Value.Parameter) > maximumSpanRatio;
                var exceedsNext = right.Next is { } next && width / (next.Value.Parameter - end) > maximumSpanRatio;
                if (!exceedsPrevious && !exceedsNext)
                    continue;
                if (inserted == maximumInsertions)
                    throw new ArithmeticException("The requested knot spacing exceeds the supported knot count.");

                // Continue with the new right half. Later passes revisit the left half.
                knots.AddAfter(left, (GetKnotSpanMidpoint(start, end), true));
                inserted++;
            }
        }
        while (previousCount != inserted);

        if (inserted == 0)
            return this;
        var values = new double[inserted * multiplicity];
        var index = 0;
        foreach (var (parameter, isNew) in knots)
        {
            if (!isNew)
                continue;
            values.AsSpan(index, multiplicity).Fill(parameter);
            index += multiplicity;
        }
        return InsertSortedKnots(values, nameof(maximumSpanRatio), allowFullMultiplicity: true);
    }

    private static void CheckKnotSpacingCapacity(LinkedList<(double Parameter, bool Inserted)> knots, double ratio, int maximumInsertions)
    {
        var minimumInsertions = 0L;
        var previousDepth = 0;
        for (var center = knots.First?.Next; center?.Previous is { } prior; center = center.Next)
        {
            var start = prior.Value.Parameter;
            var end = center.Value.Parameter;
            var leftDepth = 0;
            var rightDepth = 0;
            if (center.Next is { } next)
            {
                var left = start;
                var right = next.Value.Parameter;
                // Whenever one interval exceeds the ratio, splitting it is necessary even
                // if the other interval will be subdivided again later.
                while (true)
                {
                    var leftWidth = end - left;
                    var rightWidth = right - end;
                    if (leftWidth / rightWidth > ratio)
                    {
                        left = GetKnotSpanMidpoint(left, end);
                        leftDepth++;
                    }
                    else if (rightWidth / leftWidth > ratio)
                    {
                        right = GetKnotSpanMidpoint(end, right);
                        rightDepth++;
                    }
                    else
                        break;
                }
            }

            minimumInsertions += MinimumKnotSpacingSplits(start, end, Math.Max(previousDepth, leftDepth), ratio);
            if (minimumInsertions > maximumInsertions)
                throw new ArithmeticException("The requested knot spacing exceeds the supported knot count.");
            previousDepth = rightDepth;
        }
    }

    private static long MinimumKnotSpacingSplits(double start, double end, int requiredDepth, double ratio)
    {
        var magnitude = Math.Max(Math.Abs(start), Math.Abs(end));
        var roundoff = 4 * (magnitude - Math.BitDecrement(magnitude));
        for (var depth = Math.Min(requiredDepth, 31); depth > 0; depth--)
        {
            var width = Math.ScaleB(end - start, -depth);
            // Within one original span, a shallower cell and a deeper neighbor
            // have a nominal ratio of at least two. Check that rounding cannot
            // make such a pair acceptable before using a uniform-depth bound.
            if ((2 * width - roundoff) / (width + roundoff) > ratio)
                return (1L << depth) - 1;
        }
        return 0;
    }

    private static double GetKnotSpanMidpoint(double start, double end)
    {
        var sum = start + end;
        var midpoint = double.IsFinite(sum) ? sum / 2 : start / 2 + end / 2;
        if (!(start < midpoint && midpoint < end))
            throw new ArithmeticException("The span has no representable interior midpoint.");
        return midpoint;
    }
}
