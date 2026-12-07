// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from sm_BasisDerivs and N_BasisFindSpan in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class SplineBasis
{
    public static void ValidateKnots(
        ReadOnlySpan<double> knots, int degree, int controlPointCount, string name,
        bool requireClamped = true, bool allowBreaks = false)
    {
        var start = knots[degree];
        var end = knots[controlPointCount];
        if (end <= start || !double.IsFinite(end - start))
            throw new ArgumentException("The parameter domain must have finite, positive width.", name);
        if (requireClamped && (knots[0] != start || knots[^1] != end ||
            knots[degree + 1] == start || knots[controlPointCount - 1] == end))
            throw new ArgumentException("Each end knot must occur exactly degree plus one times.", name);
        if (!double.IsFinite(knots[^1] - knots[0]))
            throw new ArgumentException("The knot vector must have finite width.", name);

        var multiplicity = 1;
        for (var index = 1; index < knots.Length; index++)
        {
            var knot = knots[index];
            if (!double.IsFinite(knot) || knot < knots[index - 1])
                throw new ArgumentException("Knots must be finite and nondecreasing.", name);

            multiplicity = knot == knots[index - 1] ? multiplicity + 1 : 1;
            if (multiplicity > degree + 1)
                throw new ArgumentException("A knot multiplicity cannot exceed the degree plus one.", name);
            if (!allowBreaks && knot > start && knot < end && multiplicity > degree)
                throw new ArgumentException("Interior knot multiplicity cannot exceed the degree.", name);
        }
    }

    public static int Evaluate(
        ReadOnlySpan<double> knots, double parameter, Span<double> basis, Span<double> derivative,
        SplineKnotSide side = SplineKnotSide.Right)
    {
        var degree = basis.Length - 1;
        var span = FindSpan(knots, degree, parameter, side);
        return EvaluateOnSpan(knots, parameter, basis, derivative, span);
    }

    internal static int EvaluateOnSpan(ReadOnlySpan<double> knots, double parameter, Span<double> basis,
        Span<double> derivative, int span)
    {
        var degree = basis.Length - 1;
        basis[0] = 1;
        for (var order = 1; order < degree; order++)
            Expand(knots, basis, span, parameter, order);

        // The first derivative row depends only on the degree - 1 row.
        if (!derivative.IsEmpty)
        {
            var previousTerm = 0.0;
            for (var index = 0; index < degree; index++)
            {
                var knotIndex = span + index + 1;
                var term = basis[index] / (knots[knotIndex] - knots[knotIndex - degree]);
                derivative[index] = degree * (previousTerm - term);
                previousTerm = term;
            }

            derivative[degree] = degree * previousTerm;
        }

        Expand(knots, basis, span, parameter, degree);
        return span - degree;
    }

    internal static int FindSpan(
        ReadOnlySpan<double> knots, int degree, double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var upper = knots.Length - degree - 1;
        var lower = degree;
        var chooseLeft = parameter == knots[upper] || (side == SplineKnotSide.Left && parameter != knots[lower]);
        while (upper - lower > 1)
        {
            var middle = lower + (upper - lower) / 2;
            if (parameter < knots[middle] || (chooseLeft && parameter == knots[middle]))
                upper = middle;
            else
                lower = middle;
        }

        return lower;
    }

    internal static int ReadKnotMultiplicity(ReadOnlySpan<double> knots, double parameter)
    {
        var index = knots.BinarySearch(parameter);
        if (index < 0)
            return 0;
        var low = index;
        var high = index;
        while (low > 0 && knots[low - 1] == parameter)
            low--;
        while (high + 1 < knots.Length && knots[high + 1] == parameter)
            high++;
        return high - low + 1;
    }

    internal static void EvaluateDegreeRows(ReadOnlySpan<double> knots, double parameter, int span,
        int degree, int lowestDegree, Span<double> rows)
    {
        var stride = degree + 1;
        Span<double> work = stride <= 64 ? stackalloc double[stride] : new double[stride];
        work[0] = 1;
        for (var current = 0; current <= degree; current++)
        {
            if (current > 0)
                Expand(knots, work, span, parameter, current);
            if (current >= lowestDegree)
                work[..(current + 1)].CopyTo(rows.Slice((degree - current) * stride, current + 1));
        }
    }

    private static void Expand(
        ReadOnlySpan<double> knots, Span<double> basis, int span, double parameter, int order)
    {
        var saved = 0.0;
        for (var index = 0; index < order; index++)
        {
            var lower = knots[span + index + 1 - order];
            var upper = knots[span + index + 1];
            var width = upper - lower;
            var coefficient = basis[index];
            basis[index] = saved + coefficient * ((upper - parameter) / width);
            saved = coefficient * ((parameter - lower) / width);
        }

        basis[order] = saved;
    }
}
