// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the knot operations in N_CrvRefine, N_CrvSplit, and NI_ReverseKnots, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    // Cartesian and homogeneous nets store and blend their controls differently.
    // Both use the same knot traversal and control indices.
    internal interface IRefinementControls
    {
        void CopyFromSource(int source, int target, int count);
        void CopyWithinTarget(int source, int target);
        void Blend(int index, double leftDistance, double rightDistance, double width);
    }

    internal static void ValidateCurveInsertions(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<double> insertions,
        int maximum, string argumentName)
    {
        if (insertions.Length > Array.MaxLength - knots.Length)
            throw new ArgumentException("The refined knot vector would be too large.", argumentName);

        var original = degree + 1;
        for (var i = 0; i < insertions.Length;)
        {
            var knot = insertions[i++];
            var total = 1;
            while (i < insertions.Length && insertions[i] == knot)
            {
                i++;
                total++;
            }
            while (knots[original] < knot)
                original++;
            while (knots[original] == knot)
            {
                total++;
                original++;
            }
            if (total > maximum)
                throw new ArgumentException(maximum > degree
                    ? "An interior knot multiplicity cannot exceed the degree plus one."
                    : "An interior knot multiplicity cannot exceed the degree.", argumentName);
        }
    }

    internal static double[] RefineCurve<TControls>(ReadOnlySpan<double> knots, int degree,
        ReadOnlySpan<double> insertions, TControls controls)
        where TControls : struct, IRefinementControls
    {
        var added = insertions.Length;
        var refined = new double[knots.Length + added];
        var firstSpan = SplineBasis.FindSpan(knots, degree, insertions[0]);
        var lastSpan = SplineBasis.FindSpan(knots, degree, insertions[^1]);
        var leftControlCount = firstSpan - degree + 1;
        var rightKnotStart = lastSpan + degree + 1;
        knots[..(firstSpan + 1)].CopyTo(refined);
        knots[rightKnotStart..].CopyTo(refined.AsSpan(rightKnotStart + added));
        controls.CopyFromSource(0, 0, leftControlCount);
        controls.CopyFromSource(lastSpan, lastSpan + added, knots.Length - degree - 1 - lastSpan);

        // Merge from right to left so each blend uses the controls already written to its right.
        var source = lastSpan + degree;
        var target = source + added;
        for (var j = added - 1; j >= 0; j--)
        {
            var knot = insertions[j];
            while (source > firstSpan && knot <= knots[source])
            {
                controls.CopyFromSource(source - degree - 1, target - degree - 1, 1);
                refined[target--] = knots[source--];
            }

            var first = target - degree;
            controls.CopyWithinTarget(first, first - 1);
            for (var level = 1; level <= degree; level++)
            {
                var lower = knots[source - degree + level];
                var upper = refined[target + level];
                controls.Blend(first + level - 1, upper - knot, knot - lower, upper - lower);
            }
            refined[target--] = knot;
        }
        return refined;
    }

    internal static int CountCopiesEndingAt(ReadOnlySpan<double> knots, double parameter, int index)
    {
        var previous = index;
        while (previous >= 0 && knots[previous] == parameter)
            previous--;
        return index - previous;
    }

    internal static (double Parameter, int Insertions, int LeftCount, int RightStart, double[] LeftKnots, double[] RightKnots)
        PrepareCurveSplit(ReadOnlySpan<double> knots, int degree, double parameter, double snapTolerance)
    {
        if (!double.IsFinite(snapTolerance) || snapTolerance < 0)
            throw new ArgumentOutOfRangeException(nameof(snapTolerance));
        var endIndex = knots.Length - degree - 1;
        var start = knots[degree];
        var end = knots[endIndex];
        if (!(start < parameter && parameter < end))
            throw new ArgumentOutOfRangeException(nameof(parameter), "The split must be strictly inside the curve domain.");
        if (snapTolerance > 0)
        {
            for (var i = degree; i <= endIndex; i++)
            {
                if (Math.Abs(knots[i] - parameter) < snapTolerance)
                {
                    parameter = knots[i];
                    break;
                }
            }
            if (parameter == start || parameter == end)
                throw new ArgumentOutOfRangeException(nameof(parameter), "The snap tolerance puts the split at a domain endpoint.");
        }

        var span = SplineBasis.FindSpan(knots, degree, parameter);
        var multiplicity = CountCopiesEndingAt(knots, parameter, span);
        var leftCount = span - multiplicity + 1;
        // Degree copies share one boundary control. A full break has two independent controls.
        var rightStart = multiplicity > degree ? leftCount : leftCount - 1;
        var leftKnots = new double[leftCount + degree + 1];
        knots[..leftCount].CopyTo(leftKnots);
        leftKnots.AsSpan(leftCount).Fill(parameter);

        var suffix = knots[(span + 1)..];
        var rightKnots = new double[degree + 1 + suffix.Length];
        rightKnots.AsSpan(0, degree + 1).Fill(parameter);
        suffix.CopyTo(rightKnots.AsSpan(degree + 1));
        return (parameter, Math.Max(0, degree - multiplicity), leftCount, rightStart, leftKnots, rightKnots);
    }

    internal static double[] ReverseKnots(ReadOnlySpan<double> knots)
    {
        var reversed = new double[knots.Length];
        reversed[0] = knots[0];
        for (var i = 1; i < reversed.Length; i++)
        {
            var source = knots.Length - 1 - i;
            reversed[i] = ReflectParameter(knots[0], knots[^1], knots[source]);
            if (knots[source] != knots[source + 1] && reversed[i] <= reversed[i - 1])
                throw new ArithmeticException("Distinct knots would coincide after reversing the parameterization.");
        }
        return reversed;
    }

    internal static (double[] Knots, int First, int Count, int FirstInSpan, int TargetStart)
        PrepareEndpoint(ReadOnlySpan<double> knots, int degree, double parameter, bool atStart)
    {
        var controlCount = knots.Length - degree - 1;
        var boundary = knots[atStart ? degree : controlCount];
        var span = SplineBasis.FindSpan(knots, degree, boundary);
        var firstInSpan = span - degree;
        var first = atStart ? firstInSpan : 0;
        var count = atStart ? controlCount - first : span + 1;
        var result = new double[count + degree + 1];
        if (atStart)
        {
            result.AsSpan(0, degree + 1).Fill(parameter);
            knots[(span + 1)..].CopyTo(result.AsSpan(degree + 1));
        }
        else
        {
            knots[..count].CopyTo(result);
            result.AsSpan(count).Fill(parameter);
        }
        return (result, first, count, firstInSpan, atStart ? 0 : firstInSpan + 1);
    }

    internal static ParameterInterval ReverseCurveInterval(ReadOnlySpan<double> knots, ParameterInterval interval)
    {
        if (interval.HasNegativeLength || !double.IsFinite(interval.Min) || !double.IsFinite(interval.Max))
            throw new ArgumentException("The interval must have finite, ordered endpoints.", nameof(interval));

        var min = ReflectParameter(knots[0], knots[^1], interval.Max);
        var max = ReflectParameter(knots[0], knots[^1], interval.Min);
        if (!double.IsFinite(min) || !double.IsFinite(max))
            throw new ArithmeticException("The reflected interval has a nonfinite endpoint.");
        return new(min, max);
    }

    private static double ReflectParameter(double min, double max, double parameter)
    {
        if (parameter == min)
            return max;
        if (parameter == max)
            return min;

        // Group like-signed endpoints around the parameter to avoid overflow.
        double partial, remainder, third;
        if (min >= 0)
        {
            partial = AddWithResidual(max, -parameter, out remainder);
            third = min;
        }
        else if (max <= 0)
        {
            partial = AddWithResidual(min, -parameter, out remainder);
            third = max;
        }
        else
        {
            partial = AddWithResidual(min, max, out remainder);
            third = -parameter;
        }
        if (!double.IsFinite(partial))
            return partial;

        // Retain rounding residuals so a wide domain does not merge representable neighbors.
        var sum = AddWithResidual(partial, third, out var tail);
        return sum + (remainder + tail);
    }

    internal static double AddWithResidual(double left, double right, out double residual)
    {
        var sum = left + right;
        if (!double.IsFinite(sum))
        {
            residual = 0;
            return sum;
        }
        var recoveredRight = sum - left;
        residual = (left - (sum - recoveredRight)) + (right - recoveredRight);
        return sum;
    }
}
