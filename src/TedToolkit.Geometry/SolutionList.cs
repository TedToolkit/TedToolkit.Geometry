// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmSolutionArray in USD BRep v1.0.2.

using System.Collections;

namespace TedToolkit.Geometry;

/// <summary>Specifies the comparison used when inserting an ordered solution.</summary>
public enum SolutionSortKey
{
    /// <summary>Uses the first endpoint's objective value.</summary>
    Value,
    /// <summary>Uses the first parameter.</summary>
    FirstParameter,
    /// <summary>Uses the first two parameters.</summary>
    FirstTwoParameters,
    /// <summary>Uses the objective value with a parameter tie-break.</summary>
    ValueThenParameters,
    /// <summary>Uses the parameters in their stored order.</summary>
    Parameters,
}

/// <summary>Stores an ordered, resizable collection of immutable solver results.</summary>
public sealed class SolutionList : IReadOnlyList<SolverSolution>
{
    private static readonly SolverSolution EmptySlot = new(SolverSolutionKind.NodesOnly);
    private readonly List<SolverSolution> _entries;

    /// <summary>Creates an empty list with optional reserved capacity.</summary>
    public SolutionList(int capacity = 0) => _entries = new(capacity);

    /// <summary>Copies the supplied entries in their current order.</summary>
    public SolutionList(IEnumerable<SolverSolution> entries) => _entries = CopyEntries(entries);

    /// <inheritdoc/>
    public int Count => _entries.Count;

    /// <summary>Gets or sets the reserved capacity. The capacity must accommodate all current entries.</summary>
    public int Capacity { get => _entries.Capacity; set => _entries.Capacity = value; }

    /// <summary>Gets or replaces the solution at a zero-based index.</summary>
    public SolverSolution this[int index]
    {
        get => _entries[index];
        set
        {
            ArgumentNullException.ThrowIfNull(value);
            _entries[index] = value;
        }
    }

    /// <summary>Appends a solution.</summary>
    public void Add(SolverSolution solution)
    {
        ArgumentNullException.ThrowIfNull(solution);
        _entries.Add(solution);
    }

    /// <summary>Appends solutions in source order.</summary>
    public void AddRange(IEnumerable<SolverSolution> solutions) => _entries.AddRange(CopyEntries(solutions));

    /// <summary>Inserts one or more copies of a solution at the index.</summary>
    public void Insert(int index, SolverSolution solution, int count = 1)
    {
        ArgumentNullException.ThrowIfNull(solution);
        if (count == 1)
            _entries.Insert(index, solution);
        else
            _entries.InsertRange(index, Enumerable.Repeat(solution, count));
    }

    /// <summary>Inserts solutions at the index in source order.</summary>
    public void InsertRange(int index, IEnumerable<SolverSolution> solutions) =>
        _entries.InsertRange(index, CopyEntries(solutions));

    /// <summary>Removes a consecutive run of entries.</summary>
    public void RemoveRange(int index, int count = 1) => _entries.RemoveRange(index, count);

    /// <summary>Changes the entry count. Added slots contain empty node results.</summary>
    public void Resize(int count)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (count < Count)
            _entries.RemoveRange(count, Count - count);
        else if (count > Count)
            _entries.AddRange(Enumerable.Repeat(EmptySlot, count - Count));
    }

    /// <summary>Removes all entries and optionally releases reserved storage.</summary>
    public void Clear(bool releaseStorage = false)
    {
        _entries.Clear();
        if (releaseStorage)
            _entries.Capacity = 0;
    }

    /// <summary>Exchanges two stored solutions.</summary>
    public void Swap(int first, int second) => (_entries[first], _entries[second]) = (_entries[second], _entries[first]);

    /// <summary>Compares all entries in order at the storage tolerance.</summary>
    public bool IsApproximatelyEqualTo(SolutionList other)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (Count != other.Count)
            return false;
        for (var i = 0; i < Count; i++)
        {
            if (!this[i].IsApproximatelyEqualTo(other[i]))
                return false;
        }

        return true;
    }

    /// <summary>Inserts a result in order or replaces an equivalent result with a closer one.</summary>
    /// <returns>The insertion index, or null for an unresolved value or a duplicate.</returns>
    public int? AddSorted(SolverSolution solution, SolutionSortKey sortKey)
    {
        ArgumentNullException.ThrowIfNull(solution);
        if (!Enum.IsDefined(sortKey))
            throw new ArgumentOutOfRangeException(nameof(sortKey));
        if (solution.Start.Value == GlobalSearchOptions.UnresolvedObjective)
            return null;

        for (var i = 0; i < Count; i++)
        {
            var existing = _entries[i];
            if (existing.IsSameSolution(solution))
            {
                if (Math.Abs(solution.Start.Value) < Math.Abs(existing.Start.Value))
                    _entries[i] = solution;
                return null;
            }
            if (ComesAfter(existing, solution, sortKey))
            {
                _entries.Insert(i, solution);
                return i;
            }
        }

        var index = Count;
        _entries.Add(solution);
        return index;
    }

    /// <summary>Applies the native exact-coordinate seam duplicate scan to the first two parameter slots.</summary>
    public void RemoveDuplicateParameters()
    {
        for (var parameter = 0; parameter < 2; parameter++)
        {
            for (var i = 0; i < Count; i++)
            {
                var coordinate = this[i].Start.AtOrZero(parameter);
                for (var j = i + 1; j < Count; j++)
                {
                    if (this[j].Start.AtOrZero(parameter) == coordinate)
                        _entries.RemoveAt(j);
                }
            }
        }
    }

    /// <inheritdoc/>
    public IEnumerator<SolverSolution> GetEnumerator() => _entries.GetEnumerator();

    IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();

    private static List<SolverSolution> CopyEntries(IEnumerable<SolverSolution> source)
    {
        var entries = new List<SolverSolution>(source);
        foreach (var solution in entries)
            ArgumentNullException.ThrowIfNull(solution);
        return entries;
    }

    private static bool ComesAfter(SolverSolution existing, SolverSolution incoming, SolutionSortKey key)
    {
        const double tieTolerance = 1e-6;
        var left = existing.Start;
        var right = incoming.Start;
        if (key == SolutionSortKey.Value ||
            (key == SolutionSortKey.ValueThenParameters && Math.Abs(left.Value - right.Value) > tieTolerance * (1 + left.Value)))
            return left.Value > right.Value;

        var first = left.AtOrZero(0);
        var second = right.AtOrZero(0);
        if (key == SolutionSortKey.FirstParameter)
            return first > second;
        if (key == SolutionSortKey.FirstTwoParameters)
        {
            var tolerance = tieTolerance * (1 + first);
            return first > second + tolerance ||
                (Math.Abs(first - second) < tolerance && left.AtOrZero(1) > right.AtOrZero(1));
        }

        for (var i = 0; i < left.Parameters.Length; i++)
        {
            var previous = left.Parameters[i];
            var next = right.AtOrZero(i);
            var tolerance = tieTolerance * (1 + previous);
            if (previous > next + tolerance)
                return true;
            if (previous < next - tolerance)
                return false;
        }

        return false;
    }
}
