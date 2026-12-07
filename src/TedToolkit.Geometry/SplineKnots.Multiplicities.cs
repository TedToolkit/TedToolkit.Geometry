// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's basis_adv.rs knot insertion and multiplicity planning.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    /// <summary>Merges interior insertion values into an expanded knot vector.</summary>
    /// <param name="knots">A finite expanded knot vector, which may have unclamped ends or full breaks.</param>
    /// <param name="degree">The nonnegative degree of the associated basis.</param>
    /// <param name="insertions">Nondecreasing values strictly inside the active domain.</param>
    /// <returns>The merged knots. A full break can have degree plus one copies.</returns>
    /// <exception cref="ArgumentException">An input is invalid or the resulting vector exceeds its multiplicity or size limits.</exception>
    public static double[] MergeInsertions(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<double> insertions)
    {
        var endIndex = ValidateExpandedKnots(knots, degree, nameof(knots), requireClamped: false);
        var start = knots[degree];
        var previous = start;
        var end = knots[endIndex];
        foreach (var knot in insertions)
        {
            if (!(start < knot && previous <= knot && knot < end))
                throw new ArgumentException("Insertions must be nondecreasing and strictly inside the active domain.", nameof(insertions));
            previous = knot;
        }
        ValidateCurveInsertions(knots, degree, insertions, degree + 1, nameof(insertions));

        var merged = new double[knots.Length + insertions.Length];
        var source = 0;
        var target = 0;
        foreach (var knot in insertions)
        {
            while (knots[source] < knot)
                merged[target++] = knots[source++];
            merged[target++] = knot;
        }
        knots[source..].CopyTo(merged.AsSpan(target));
        return merged;
    }

    /// <summary>Plans the same increase in multiplicity for each distinct interior knot.</summary>
    /// <param name="knots">A finite expanded knot vector, which may have unclamped ends or full breaks.</param>
    /// <param name="degree">The nonnegative degree of the associated basis.</param>
    /// <param name="count">The nonnegative increase in each interior knot's multiplicity.</param>
    /// <returns>The sorted insertions to perform. Zero increase or no interior knots yields an empty array.</returns>
    /// <exception cref="ArgumentException">An input is invalid or the resulting interior multiplicity would exceed the degree.</exception>
    public static double[] PlanMultiplicityIncrease(ReadOnlySpan<double> knots, int degree, int count)
    {
        var end = ValidateExpandedKnots(knots, degree, nameof(knots), requireClamped: false);
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (count == 0)
            return [];

        var insertions = new List<double>();
        for (var i = FindKnotRunEnd(knots, degree, end); i < end;)
        {
            var next = FindKnotRunEnd(knots, i, end);
            if (count > degree - (next - i))
                throw new ArgumentException("The increased multiplicity would exceed the degree.", nameof(count));
            if (count > Array.MaxLength - knots.Length - insertions.Count)
                throw new ArgumentException("The refined knot vector would be too large.", nameof(count));
            AppendKnotCopies(insertions, knots[i], count);
            i = next;
        }
        return insertions.ToArray();
    }

    /// <summary>Plans pairwise compatibility of two clamped knot vectors of the same degree.</summary>
    /// <param name="first">The first finite expanded knot vector.</param>
    /// <param name="second">The second finite expanded knot vector.</param>
    /// <param name="degree">The common positive degree.</param>
    /// <param name="tolerance">A nonnegative parameter distance. Distinct interior knots strictly closer than this distance are treated as aligned.</param>
    /// <returns>Copies of the two knot vectors and the additional interior values for each. If the ends differ by more than
    /// the tolerance, the shorter domain is mapped to the longer domain. The second domain is used when widths are equal.
    /// An aligned run receives any missing copies at its existing value.</returns>
    /// <exception cref="ArgumentException">An input is invalid or a compatible insertion would lie outside the open active domain.</exception>
    /// <exception cref="ArithmeticException">Rescaling would merge distinct knots or exceed the finite parameter range.</exception>
    public static (double[] FirstKnots, double[] SecondKnots, double[] FirstInsertions, double[] SecondInsertions)
        PlanPairwiseCompatibility(ReadOnlySpan<double> first, ReadOnlySpan<double> second, int degree, double tolerance = 1e-12)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(degree);
        if (!double.IsFinite(tolerance) || tolerance < 0)
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var endFirst = ValidateExpandedKnots(first, degree, nameof(first), requireClamped: true);
        var endSecond = ValidateExpandedKnots(second, degree, nameof(second), requireClamped: true);
        var firstKnots = first.ToArray();
        var secondKnots = second.ToArray();
        if (Math.Abs(first[0] - second[0]) > tolerance || Math.Abs(first[^1] - second[^1]) > tolerance)
        {
            if (first[^1] - first[0] > second[^1] - second[0])
                Rescale(second, secondKnots, first[0], first[^1]);
            else
                Rescale(first, firstKnots, second[0], second[^1]);
        }

        var firstInsertions = new List<double>();
        var secondInsertions = new List<double>();
        var i = degree + 1;
        var j = degree + 1;
        while (i < endFirst || j < endSecond)
        {
            var a = i < endFirst ? firstKnots[i] : double.PositiveInfinity;
            var b = j < endSecond ? secondKnots[j] : double.PositiveInfinity;
            if (a == b || Math.Abs(a - b) < tolerance)
            {
                var nextI = FindKnotRunEnd(firstKnots, i, endFirst);
                var nextJ = FindKnotRunEnd(secondKnots, j, endSecond);
                var difference = (nextI - i) - (nextJ - j);
                if (difference < 0)
                    AppendKnotCopies(firstInsertions, a, -difference);
                else if (difference > 0)
                    AppendKnotCopies(secondInsertions, b, difference);
                i = nextI;
                j = nextJ;
            }
            else if (a < b)
            {
                var nextI = FindKnotRunEnd(firstKnots, i, endFirst);
                AddMissing(secondInsertions, a, nextI - i, secondKnots);
                i = nextI;
            }
            else
            {
                var nextJ = FindKnotRunEnd(secondKnots, j, endSecond);
                AddMissing(firstInsertions, b, nextJ - j, firstKnots);
                j = nextJ;
            }
        }
        firstInsertions.Sort();
        secondInsertions.Sort();
        ValidateCurveInsertions(firstKnots, degree, CollectionsMarshal.AsSpan(firstInsertions), degree, nameof(first));
        ValidateCurveInsertions(secondKnots, degree, CollectionsMarshal.AsSpan(secondInsertions), degree, nameof(second));
        return (firstKnots, secondKnots, firstInsertions.ToArray(), secondInsertions.ToArray());

        static void AddMissing(List<double> insertions, double knot, int count, double[] target)
        {
            if (!(target[0] < knot && knot < target[^1]))
                throw new ArgumentException("An unmatched knot lies outside the other vector's open active domain.");
            AppendKnotCopies(insertions, knot, count);
        }

        static void Rescale(ReadOnlySpan<double> knots, Span<double> mapped, double min, double max)
        {
            MapAffine(knots, mapped, knots[0], knots[^1], new(min, max));
            ValidateMappedKnots(knots, mapped);
        }
    }

    internal static int ValidateExpandedKnots(ReadOnlySpan<double> knots, int degree, string name, bool requireClamped)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(degree);
        if (knots.Length < 2L * degree + 2)
            throw new ArgumentException("The knot vector is too short for the degree.", name);
        var end = knots.Length - degree - 1;
        SplineBasis.ValidateKnots(knots, degree, end, name, requireClamped, allowBreaks: !requireClamped);
        return end;
    }

    private static int FindKnotRunEnd(ReadOnlySpan<double> knots, int first, int end)
    {
        if (first == end)
            return end;
        var next = first + 1;
        while (next < end && knots[next] == knots[first])
            next++;
        return next;
    }

    private static void AppendKnotCopies(List<double> values, double knot, int count)
    {
        for (var i = 0; i < count; i++)
            values.Add(knot);
    }
}
