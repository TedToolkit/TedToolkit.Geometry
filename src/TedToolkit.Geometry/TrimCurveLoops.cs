// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the oriented loop edits and sampling in SolidCore's topology/trimming_tools/curve_loops.rs.

namespace TedToolkit.Geometry;

/// <summary>The positions of the incoming and outgoing uses at a junction in an ordered loop.</summary>
public readonly record struct TrimCurveJunction(int Entering, int Leaving);

/// <summary>The loops after an iso cut, together with the common spline of the two new boundary uses.</summary>
/// <param name="Loops">The reorganized loops, with one new occurrence on each side of the cut.</param>
/// <param name="Segment">The bounded iso curve with its original parameters.</param>
/// <param name="ForwardCurveIndex">The caller's curve index for the forward occurrence.</param>
/// <param name="ReverseCurveIndex">The caller's curve index for the reversed occurrence.</param>
public sealed record TrimCurveLoopSplit(TrimCurveLoops Loops, BSplineCurve Segment, int ForwardCurveIndex, int ReverseCurveIndex);

/// <summary>Ordered curve uses of already assembled trim loops. Indices in a loop refer to a caller-owned curve collection.</summary>
public sealed partial class TrimCurveLoops
{
    private readonly OrientedCurveIndex[] _curves;
    private readonly int[] _counts;
    private readonly int[] _starts;

    /// <summary>Copies the supplied uses and groups them by their positive per-loop counts.</summary>
    /// <param name="curves">The uses in cyclic traversal order within each loop.</param>
    /// <param name="loopCounts">The number of uses in each consecutive loop.</param>
    /// <exception cref="ArgumentException">The counts do not partition the curve uses or an index is negative.</exception>
    public TrimCurveLoops(ReadOnlySpan<OrientedCurveIndex> curves, ReadOnlySpan<int> loopCounts)
    {
        _curves = curves.ToArray();
        _counts = loopCounts.ToArray();
        _starts = new int[_counts.Length + 1];
        for (var i = 0; i < _counts.Length; i++)
        {
            if (_counts[i] <= 0 || _counts[i] > _curves.Length - _starts[i])
                throw new ArgumentException("Each loop must have a positive count within the supplied curve uses.", nameof(loopCounts));
            _starts[i + 1] = _starts[i] + _counts[i];
        }
        if (_starts[^1] != _curves.Length)
            throw new ArgumentException("The loop counts must cover all curve uses.", nameof(loopCounts));
        foreach (var curve in _curves)
            if (curve.CurveIndex < 0)
                throw new ArgumentException("Curve indices must be nonnegative.", nameof(curves));
    }

    /// <summary>Gets the oriented uses in loop order.</summary>
    public ReadOnlySpan<OrientedCurveIndex> Curves => _curves;

    /// <summary>Gets the number of curve uses in each loop.</summary>
    public ReadOnlySpan<int> LoopCounts => _counts;

    /// <summary>Gets the half-open range of positions occupied by a loop.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The loop index is outside the collection.</exception>
    public Range GetLoopRange(int loopIndex)
    {
        if ((uint)loopIndex >= (uint)_counts.Length)
            throw new ArgumentOutOfRangeException(nameof(loopIndex));
        return _starts[loopIndex].._starts[loopIndex + 1];
    }

    /// <summary>Finds the entering and leaving positions of an unordered pair of adjacent uses.</summary>
    /// <remarks>If a two-curve loop has two possible junctions, the last use enters and the first leaves.</remarks>
    public bool TryGetJunction(int first, int second, out TrimCurveJunction junction)
    {
        junction = default;
        if ((uint)first >= (uint)_curves.Length || (uint)second >= (uint)_curves.Length)
            return false;
        var loop = FindLoop(first);
        var start = _starts[loop];
        var end = _starts[loop + 1] - 1;
        if (second < start || second > end)
            return false;
        if (first == start && second == end || second == start && first == end)
        {
            junction = new(end, start);
            return true;
        }
        if (Math.Abs(first - second) != 1)
            return false;
        junction = new(Math.Min(first, second), Math.Max(first, second));
        return true;
    }

    /// <summary>Appends the selected loop of another layout. Both layouts use the same curve index space.</summary>
    /// <exception cref="ArgumentNullException">The source layout is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The loop index is outside the source layout.</exception>
    public TrimCurveLoops AppendLoop(TrimCurveLoops source, int loopIndex)
    {
        ArgumentNullException.ThrowIfNull(source);
        var range = source.GetLoopRange(loopIndex);
        return new([.. _curves, .. source.Curves[range]], [.. _counts, source._counts[loopIndex]]);
    }

    /// <summary>Inserts a curve use after the selected position, inheriting its orientation.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The selected position or new curve index is invalid.</exception>
    public TrimCurveLoops InsertAfter(int position, int newCurveIndex)
    {
        var loop = FindLoop(position);
        if (newCurveIndex < 0)
            throw new ArgumentOutOfRangeException(nameof(newCurveIndex));
        var counts = (int[])_counts.Clone();
        counts[loop]++;
        return new([.. Curves[..(position + 1)], new(newCurveIndex, _curves[position].Reversed), .. Curves[(position + 1)..]], counts);
    }

    /// <summary>Splits one loop at two junctions by inserting a bounded iso curve in opposite directions.</summary>
    /// <param name="start">The loop junction at the lower cut parameter.</param>
    /// <param name="end">The loop junction at the upper cut parameter.</param>
    /// <param name="isoCurve">The spline to bound and insert.</param>
    /// <param name="interval">The positive cut interval in the spline's natural domain.</param>
    /// <param name="firstNewCurveIndex">The first of two consecutive unused indices in the caller's curve collection.</param>
    /// <returns>The edited loops and the shared immutable segment to place at the two new indices.</returns>
    /// <exception cref="ArgumentException">The junctions are invalid, coincide, or belong to different loops.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The supplied indices or cut interval are invalid.</exception>
    public TrimCurveLoopSplit SplitAlongIsoCurve(TrimCurveJunction start, TrimCurveJunction end, BSplineCurve isoCurve,
        ParameterInterval interval, int firstNewCurveIndex)
    {
        ArgumentNullException.ThrowIfNull(isoCurve);
        var loop = FindLoop(start.Entering);
        var first = _starts[loop];
        var limit = _starts[loop + 1];
        if (start.Entering == end.Entering || !IsJunction(start) || !IsJunction(end))
            throw new ArgumentException("The cut requires two distinct junctions of the same loop.");
        if (firstNewCurveIndex is < 0 or int.MaxValue ||
            _curves.Any(use => use.CurveIndex == firstNewCurveIndex || use.CurveIndex == firstNewCurveIndex + 1))
            throw new ArgumentOutOfRangeException(nameof(firstNewCurveIndex));
        var segment = isoCurve.Extract(interval);
        var uses = new List<OrientedCurveIndex>(_curves.Length + 2);
        var counts = new List<int>(_counts.Length + 1);
        uses.AddRange(Curves[..first].ToArray());
        counts.AddRange(LoopCounts[..loop].ToArray());
        AddSide(firstNewCurveIndex, false, end.Leaving, start.Entering);
        AddSide(firstNewCurveIndex + 1, true, start.Leaving, end.Entering);
        uses.AddRange(Curves[limit..].ToArray());
        counts.AddRange(LoopCounts[(loop + 1)..].ToArray());
        return new(new(uses.ToArray(), counts.ToArray()), segment, firstNewCurveIndex, firstNewCurveIndex + 1);

        bool IsJunction(TrimCurveJunction junction) => junction.Entering >= first && junction.Entering < limit &&
            junction.Leaving == Next(junction.Entering);

        void AddSide(int index, bool reverse, int from, int to)
        {
            var before = uses.Count;
            uses.Add(new(index, reverse));
            while (from != to)
            {
                uses.Add(_curves[from]);
                from = Next(from);
            }
            uses.Add(_curves[to]);
            counts.Add(uses.Count - before);
        }

        int Next(int position) => position + 1 == limit ? first : position + 1;
    }

    private int FindLoop(int position)
    {
        if ((uint)position >= (uint)_curves.Length)
            throw new ArgumentOutOfRangeException(nameof(position));
        var result = Array.BinarySearch(_starts, position);
        return result >= 0 ? result : ~result - 1;
    }
}
