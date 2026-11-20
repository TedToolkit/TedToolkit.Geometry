// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from sm_BasisDerivs and N_BasisFindSpan in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

internal static class SplineBasis
{
    public static void ValidateKnots(ReadOnlySpan<double> knots, int degree, int controlPointCount, string name)
    {
        var start = knots[degree];
        var end = knots[controlPointCount];
        if (end <= start || !double.IsFinite(end - start))
            throw new ArgumentException("The parameter domain must have finite, positive width.", name);
        if (knots[0] != start || knots[^1] != end || knots[degree + 1] == start || knots[controlPointCount - 1] == end)
            throw new ArgumentException("Each end knot must occur exactly degree plus one times.", name);

        var multiplicity = 1;
        for (var index = 1; index < knots.Length; index++)
        {
            var knot = knots[index];
            if (!double.IsFinite(knot) || knot < knots[index - 1])
                throw new ArgumentException("Knots must be finite and nondecreasing.", name);

            multiplicity = knot == knots[index - 1] ? multiplicity + 1 : 1;
            if (knot > start && knot < end && multiplicity > degree)
                throw new ArgumentException("Interior knot multiplicity cannot exceed the degree.", name);
        }
    }

    public static int Evaluate(
        ReadOnlySpan<double> knots, double parameter, Span<double> basis, Span<double> derivative)
    {
        var degree = basis.Length - 1;
        var span = FindSpan(knots, degree, parameter);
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

    private static int FindSpan(ReadOnlySpan<double> knots, int degree, double parameter)
    {
        var upper = knots.Length - degree - 1;
        var lower = degree;
        while (upper - lower > 1)
        {
            var middle = lower + (upper - lower) / 2;
            if (parameter < knots[middle])
                upper = middle;
            else
                lower = middle;
        }

        return lower;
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
