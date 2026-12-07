// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts smgu_InsertKnotsIntoKnotVector and smgu_GetGrevilleAbscissa in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Parameter-space operations on B-spline knot sequences.</summary>
public static partial class SplineKnots
{
    /// <summary>Computes the average of the next positive-degree knot window at the supplied index.</summary>
    /// <param name="knots">The knots, with multiplicities expanded.</param>
    /// <param name="degree">The positive number of knots to average.</param>
    /// <param name="index">The index preceding the averaged window.</param>
    /// <param name="parameter">The Greville abscissa.</param>
    /// <returns>False for an invalid window or a non-finite or decreasing value in the window.</returns>
    public static bool TryGetGrevilleAbscissa(ReadOnlySpan<double> knots, int degree, int index, out double parameter)
    {
        parameter = 0;
        if (degree <= 0 || index < 0 || (long)index + degree >= knots.Length)
            return false;

        var window = knots.Slice(index + 1, degree);
        var previous = double.NegativeInfinity;
        foreach (var knot in window)
        {
            if (!double.IsFinite(knot) || knot < previous)
                return false;
            previous = knot;
        }

        parameter = Average(window);
        return true;
    }

    /// <summary>Distributes a requested number of distinct new knots over an interval of a knot sequence.</summary>
    /// <param name="knots">Finite nondecreasing knots, with repetitions allowed.</param>
    /// <param name="interval">The finite interval of interest inside the existing knot range.</param>
    /// <param name="count">The requested number of new knots. Zero returns an empty sequence.</param>
    /// <param name="insertions">The sorted new values on success, or an empty array on failure.</param>
    /// <returns>False for invalid input or when there are too few distinct representable values.</returns>
    /// <remarks>Eligible endpoints consume the budget first, in increasing order. Near-existing endpoints are left out.</remarks>
    public static bool TryDistributeInsertions(ReadOnlySpan<double> knots, ParameterInterval interval, int count, out double[] insertions)
    {
        insertions = [];
        if (count == 0)
            return true;
        if (count < 0 || count > Array.MaxLength || knots.Length < 2 ||
            !double.IsFinite(interval.Min) || !double.IsFinite(interval.Max) || interval.Min > interval.Max)
            return false;

        var distinct = new List<double>();
        foreach (var knot in knots)
        {
            if (!double.IsFinite(knot) || (distinct.Count > 0 && knot < distinct[^1]))
                return false;
            if (distinct.Count == 0 || knot > distinct[^1])
                distinct.Add(knot);
        }

        var lower = interval.Min;
        var upper = interval.Max;
        if (distinct.Count < 2 || lower < distinct[0] || upper > distinct[^1])
            return false;

        var addLower = !IsNearKnot(distinct, lower);
        var addUpper = upper > lower && !IsNearKnot(distinct, upper);
        if (count == 1 && (addLower || addUpper))
        {
            insertions = [addLower ? lower : upper];
            return true;
        }
        if (upper == lower)
            return false;

        var remaining = count - (addLower ? 1 : 0) - (addUpper ? 1 : 0);
        var spans = new List<InsertionSpan>();
        if (remaining > 0 && !TryAllocate(distinct, lower, upper, remaining, spans))
            return false;

        var result = new double[count];
        var target = 0;
        if (addLower)
            result[target++] = lower;

        foreach (var span in spans)
        {
            FillEvenInsertions(span.Lower, span.Upper, result.AsSpan(target, span.Count));
            target += span.Count;
        }

        if (addUpper)
            result[target] = upper;
        insertions = result;
        return true;
    }

    // SolidCore's surface/surface/assert_valid.rs compares distinct knot values and their exact multiplicities.
    internal static bool HasSameLayout(ReadOnlySpan<double> first, ReadOnlySpan<double> second, CancellationToken cancellationToken)
    {
        if (first.Length != second.Length)
            return false;
        for (var i = 0; i < first.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var tolerance = 1e-12 * (1 + Math.Max(Math.Abs(first[i]), Math.Abs(second[i])));
            if (Math.Abs(first[i] - second[i]) > tolerance ||
                i > 0 && (first[i] == first[i - 1]) != (second[i] == second[i - 1]))
                return false;
        }
        return true;
    }

    internal static double Average(ReadOnlySpan<double> window)
    {
        var magnitude = Math.Max(Math.Abs(window[0]), Math.Abs(window[^1]));
        if (magnitude == 0)
            return 0;

        var power = Math.ILogB(magnitude);
        var sum = 0d;
        var correction = 0d;
        foreach (var knot in window)
        {
            var term = Math.ScaleB(knot, -power);
            var next = sum + term;
            correction += Math.Abs(sum) >= Math.Abs(term) ? (sum - next) + term : (term - next) + sum;
            sum = next;
        }

        return Math.Clamp(Math.ScaleB((sum + correction) / window.Length, power), window[0], window[^1]);
    }

    private static bool IsNearKnot(List<double> knots, double bound)
    {
        var rank = knots.BinarySearch(bound);
        if (rank >= 0)
            return true;
        rank = ~rank;
        return (rank > 0 && WithinKnotMargin(knots, rank - 1, bound)) ||
            (rank < knots.Count && WithinKnotMargin(knots, rank, bound));
    }

    private static bool WithinKnotMargin(List<double> knots, int index, double bound)
    {
        var left = knots[Math.Max(0, index - 1)];
        var right = knots[Math.Min(knots.Count - 1, index + 1)];
        var divisor = index == 0 || index == knots.Count - 1 ? 50 : 100;
        var width = right - left;
        var margin = double.IsFinite(width) ? width / divisor : right / divisor - left / divisor;
        return Math.Abs(bound - knots[index]) <= margin;
    }

    private static bool TryAllocate(List<double> knots, double lower, double upper, int requested, List<InsertionSpan> spans)
    {
        var scale = double.IsFinite(upper - lower) ? 1d : 0.5;
        var length = upper * scale - lower * scale;
        var left = lower;
        long total = 0;
        long available = 0;
        foreach (var knot in knots)
        {
            if (knot <= lower)
                continue;
            if (knot >= upper)
                break;
            AddSpan(knot);
        }
        AddSpan(upper);
        if (available < requested)
            return false;
        if (total == requested)
            return true;

        var order = Enumerable.Range(0, spans.Count).ToArray();
        Array.Sort(order, (a, b) =>
        {
            var comparison = spans[a].Density.CompareTo(spans[b].Density);
            return comparison != 0 ? comparison : a.CompareTo(b);
        });

        // Remove surplus knots from the densest spans first, preserving the native tie order.
        for (var i = 0; total > requested; i = (i + 1) % order.Length)
        {
            var index = order[i];
            var span = spans[index];
            if (span.Count == 0)
                continue;
            spans[index] = span with { Count = span.Count - 1 };
            total--;
        }

        // A span capped by the representable grid can leave a shortage.
        for (var i = order.Length - 1; total < requested; i--)
        {
            var index = order[i];
            var span = spans[index];
            var added = (int)Math.Min(requested - total, span.Capacity - span.Count);
            spans[index] = span with { Count = span.Count + added };
            total += added;
        }
        return true;

        void AddSpan(double right)
        {
            var capacity = (int)Math.Min((ulong)requested + 1, OrderedBits(right) - OrderedBits(left) - 1);
            if (capacity > 0)
            {
                var fraction = (right * scale - left * scale) / length;
                var count = (int)Math.Min(capacity, Math.Floor(fraction * requested + 1.01));
                spans.Add(new(left, right, fraction / (count + 1.0), capacity, count));
                total += count;
                available += capacity;
            }
            left = right;
        }
    }

    private static double Interpolate(double lower, double upper, double fraction)
    {
        var width = upper - lower;
        return double.IsFinite(width) ? lower + fraction * width : (1 - fraction) * lower + fraction * upper;
    }

    internal static void FillEvenInsertions(double lower, double upper, Span<double> insertions)
    {
        for (var i = 0; i < insertions.Length; i++)
            insertions[i] = Interpolate(lower, upper, (i + 1.0) / (insertions.Length + 1.0));
        FitInteriorParameters(lower, upper, insertions);
    }

    internal static bool HasInteriorParameterCapacity(double lower, double upper, int count) =>
        (ulong)count < OrderedBits(upper) - OrderedBits(lower);

    internal static void FitInteriorParameters(double lower, double upper, Span<double> parameters)
    {
        var previous = OrderedBits(lower);
        var last = OrderedBits(upper);
        for (var i = 0; i < parameters.Length; i++)
        {
            // Keep one representable slot for every remaining parameter before the right anchor.
            previous = Math.Clamp(OrderedBits(parameters[i]), previous + 1, last - (ulong)(parameters.Length - i));
            parameters[i] = FromOrderedBits(previous);
        }
    }

    private const ulong Sign = 1UL << 63;

    internal static double ParameterGridMidpoint(double first, double second)
    {
        var lower = OrderedBits(Math.Min(first, second));
        var upper = OrderedBits(Math.Max(first, second));
        return FromOrderedBits(lower + (upper - lower) / 2);
    }

    private static ulong OrderedBits(double value)
    {
        var bits = BitConverter.DoubleToUInt64Bits(value);
        return (bits & Sign) == 0 ? bits + Sign : (~bits) + 1;
    }

    private static double FromOrderedBits(ulong bits) =>
        BitConverter.UInt64BitsToDouble(bits >= Sign ? bits - Sign : ~(bits - 1));

    private readonly record struct InsertionSpan(double Lower, double Upper, double Density, int Capacity, int Count);
}
