// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmGlobalSolver::AddSortedSolution and its range combination helper, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Collects ordered global solver results and retains the running objective bound.</summary>
/// <remarks>Use one accumulator per solve. The same sort key should be used for every insertion.</remarks>
public class GlobalSolutionAccumulator
{
    private const double ParameterTolerance = 1e-12;
    private const double SortTolerance = 1e-6;
    private const int MergeLimit = 100;
    private readonly SolutionList _solutions = new();
    private readonly GlobalSearchMode _mode;
    private readonly bool _keepSingle;
    private readonly double _tolerance;

    /// <summary>Creates a result accumulator for the search options.</summary>
    /// <param name="options">The search mode, tolerance, and optional initial objective bound.</param>
    /// <param name="keepSingle">Whether to retain only the first sorted result after insertion.</param>
    /// <exception cref="ArgumentException">The search mode, tolerance, or initial bound is invalid.</exception>
    public GlobalSolutionAccumulator(GlobalSearchOptions options = default, bool keepSingle = false)
    {
        _mode = options.Mode;
        _tolerance = options.Tolerance;
        _keepSingle = keepSingle;
        if (!options.HasValidObjectiveSettings)
            throw new ArgumentException("The search mode, tolerance, or initial bound is invalid.", nameof(options));

        BestSquared = options.StartingBound;
    }

    /// <summary>Gets the current objective bound in the solver's squared objective units.</summary>
    public double BestSquared { get; private set; }

    /// <summary>Gets the results in their current order.</summary>
    public IReadOnlyList<SolverSolution> Solutions => _solutions;

    private bool IsMinimum => _mode is GlobalSearchMode.MinimizeDistance or GlobalSearchMode.DirectedMinimize
        or GlobalSearchMode.ProjectedMinimize or GlobalSearchMode.RayIntersection;

    private bool IsMaximum => _mode is GlobalSearchMode.MaximizeDistance or GlobalSearchMode.DirectedMaximize
        or GlobalSearchMode.ProjectedMaximize;

    /// <summary>Inserts or combines an acceptable result using the provided sort key.</summary>
    /// <param name="solution">The candidate solution.</param>
    /// <param name="sortKey">The ordering for this solve.</param>
    /// <param name="combineContiguousRanges">Whether matching range endpoints alone permit a merge.</param>
    public void Add(SolverSolution solution, SolutionSortKey sortKey, bool combineContiguousRanges = true)
    {
        ArgumentNullException.ThrowIfNull(solution);
        if (!Enum.IsDefined(sortKey))
            throw new ArgumentOutOfRangeException(nameof(sortKey));
        if (solution.Start.Value == GlobalSearchOptions.UnresolvedObjective || !AcceptObjective(solution.Start.Value))
            return;

        var index = _solutions.Count;
        for (var i = 0; i < _solutions.Count; i++)
        {
            var existing = _solutions[i];
            if (CompareSolutions(solution, existing, out var preferred) == SolutionRelationship.Identical)
            {
                if (preferred is not null)
                    _solutions[i] = preferred;
                else if (Math.Abs(solution.Start.Value) < Math.Abs(existing.Start.Value))
                    _solutions[i] = solution;
                return;
            }

            if (ComesAfter(existing, solution, sortKey))
            {
                index = i;
                break;
            }
        }

        _solutions.Insert(index, solution);
        var merged = true;
        while (merged && _solutions.Count < MergeLimit)
        {
            merged = false;
            for (var i = 0; i + 1 < _solutions.Count && !merged; i++)
            {
                for (var j = i + 1; j < _solutions.Count; j++)
                {
                    if (!TryCombine(i, j, combineContiguousRanges))
                        continue;
                    merged = true;
                    break;
                }
            }
        }

        if (_keepSingle)
            _solutions.Resize(1);
        TrimOutsideTolerance();
    }

    /// <summary>Checks duplicate geometry and parameters and optionally chooses which result to retain.</summary>
    protected virtual SolutionRelationship CompareSolutions(
        SolverSolution incoming, SolverSolution existing, out SolverSolution? preferred)
    {
        preferred = null;
        var relationship = incoming.CompareForInsertion(existing, 100 * ParameterTolerance);
        if (relationship == SolutionRelationship.Identical)
        {
            // Match SolidCore's WR-21 ordering for duplicate maximum candidates.
            var replace = IsMaximum ? incoming.Start.Value > existing.Start.Value
                : incoming.Start.Value < existing.Start.Value;
            preferred = replace ? incoming : existing;
        }
        return relationship;
    }

    private bool AcceptObjective(double value)
    {
        var squared = value * value;
        var best = Math.Sqrt(Math.Abs(BestSquared));
        if (GlobalSearchOptions.IsSignedObjective(_mode))
        {
            if ((value < 0 ? -squared : squared) < BestSquared)
                BestSquared = squared;
            else if (value > Math.CopySign(best, BestSquared) + _tolerance)
                return false;
        }
        else if (IsMinimum)
        {
            if (squared < BestSquared)
                BestSquared = squared;
            else if (value > best + _tolerance)
                return false;
        }
        else if (IsMaximum)
        {
            if (squared > BestSquared)
                BestSquared = squared;
            else if (value < best - _tolerance)
                return false;
        }

        return true;
    }

    private bool ComesAfter(SolverSolution existing, SolverSolution incoming, SolutionSortKey key)
    {
        var left = existing.Start;
        var right = incoming.Start;
        if (key == SolutionSortKey.Value ||
            (key == SolutionSortKey.ValueThenParameters && Math.Abs(left.Value - right.Value) > ParameterTolerance))
            return IsMaximum ? left.Value < right.Value : left.Value > right.Value;

        if (key == SolutionSortKey.FirstParameter)
        {
            var difference = left.AtOrZero(0) - right.AtOrZero(0);
            return left.AtOrZero(0) > right.AtOrZero(0) ||
                (existing.Kind == SolverSolutionKind.Range && Math.Abs(difference) < (1 + left.AtOrZero(0)) * ParameterTolerance);
        }
        if (key == SolutionSortKey.FirstTwoParameters)
            return left.AtOrZero(0) > right.AtOrZero(0) && left.AtOrZero(1) > right.AtOrZero(1);

        var order = 0;
        for (var i = 0; i < left.Parameters.Length; i++)
        {
            var oldParameter = left.AtOrZero(i);
            var newParameter = right.AtOrZero(i);
            if (order == 0)
                order = oldParameter.CompareTo(newParameter);
            if (Math.Abs(oldParameter - newParameter) > (1 + oldParameter) * SortTolerance)
                break;

            if (i + 1 < left.Parameters.Length)
            {
                var oldNext = left.AtOrZero(i + 1);
                var newNext = right.AtOrZero(i + 1);
                if (Math.Abs(oldNext - newNext) > (1 + oldNext) * SortTolerance)
                    return oldNext > newNext;
            }
        }

        return order > 0;
    }

    private void TrimOutsideTolerance()
    {
        if (_solutions.Count < 2 || !(IsMinimum || IsMaximum ||
            _mode is GlobalSearchMode.SignedDirectedMinimize or GlobalSearchMode.SignedDirectedMinimize3d or GlobalSearchMode.SignedPivotMinimize))
            return;

        var first = _solutions[0];
        var tolerance = _mode == GlobalSearchMode.RayIntersection
            ? Math.Max(_tolerance, first.GetObjectTolerance(0) + _solutions[^1].GetObjectTolerance(0))
            : _tolerance;
        while (_solutions.Count > 1 && Math.Abs(first.Start.Value - _solutions[^1].Start.Value) > tolerance)
            _solutions.Resize(_solutions.Count - 1);
    }

    private bool TryCombine(int firstIndex, int secondIndex, bool combineContiguousRanges)
    {
        var first = _solutions[firstIndex];
        var second = _solutions[secondIndex];
        if (first.Kind == SolverSolutionKind.Range)
        {
            var start = first.ClassifyEnd(second);
            if (second.Kind == SolverSolutionKind.Point)
            {
                if (start == SolutionEndLocation.Within && _mode == GlobalSearchMode.Intersect &&
                    (second.Start.Value < first.Start.Value * 100 || second.Start.Value < first.End.Value * 100))
                {
                    _solutions[firstIndex] = first.WithRange(first.Start, second.Start);
                    _solutions[secondIndex] = second.WithRange(second.Start, first.End);
                    return false;
                }

                if (start is SolutionEndLocation.AtStart or SolutionEndLocation.Within or SolutionEndLocation.AtEnd)
                    return Merge(firstIndex, secondIndex, first);

                return false;
            }

            var end = first.ClassifyEnd(second, useEnd: true);
            if (start > SolutionEndLocation.AtEnd || end == SolutionEndLocation.Inconsistent || end < SolutionEndLocation.AtStart)
                return false;
            if (!combineContiguousRanges &&
                ((start == SolutionEndLocation.AtEnd && end == SolutionEndLocation.AfterEnd) ||
                 (start == SolutionEndLocation.BeforeStart && end == SolutionEndLocation.AtStart)))
                return false;

            var firstEndpoint = start == SolutionEndLocation.BeforeStart ? second.Start : first.Start;
            var lastEndpoint = end == SolutionEndLocation.AfterEnd ? second.End : first.End;
            return Merge(firstIndex, secondIndex, first.WithRange(firstEndpoint, lastEndpoint));
        }

        if (second.Kind == SolverSolutionKind.Range &&
            second.ClassifyEnd(first) is SolutionEndLocation.AtStart or SolutionEndLocation.Within or SolutionEndLocation.AtEnd)
            return Merge(firstIndex, secondIndex, second);

        return false;
    }

    private bool Merge(int firstIndex, int secondIndex, SolverSolution combined)
    {
        _solutions[firstIndex] = combined;
        _solutions.RemoveRange(secondIndex);
        return true;
    }
}
