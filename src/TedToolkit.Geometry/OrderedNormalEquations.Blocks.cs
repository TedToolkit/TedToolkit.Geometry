// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts BlockNormal in SolidCore's geom/ordered_solve.rs.

namespace TedToolkit.Geometry;

public sealed partial class OrderedNormalEquations
{
    private sealed class BlockAssembly(int?[] owners)
    {
        private readonly SortedDictionary<(int Row, int Column), double> _entries = new();

        internal void Add(int row, int column, double value)
        {
            if (value == 0)
                return;
            var key = (row, column);
            _entries[key] = _entries.GetValueOrDefault(key) + value;
        }

        internal OrderedSolveStatus Solve(ReadOnlySpan<double> rightHandSide, Span<double> solution, out int sharedUnknownCount)
        {
            var owner = PromoteCrossPatchCoordinates();
            var positions = new int[owner.Length];
            var shared = new List<int>();
            var patches = new SortedDictionary<int, Patch>();
            for (var coordinate = 0; coordinate < owner.Length; coordinate++)
            {
                if (owner[coordinate] is int patchId)
                {
                    if (!patches.TryGetValue(patchId, out var patch))
                    {
                        patch = new();
                        patches.Add(patchId, patch);
                    }
                    positions[coordinate] = patch.Coordinates.Count;
                    patch.Coordinates.Add(coordinate);
                }
                else
                {
                    positions[coordinate] = shared.Count;
                    shared.Add(coordinate);
                }
            }
            sharedUnknownCount = shared.Count;
            if (shared.Count > MaximumSharedUnknowns)
                return OrderedSolveStatus.SharedLimit;

            var schur = new double[shared.Count * shared.Count];
            foreach (var ((row, column), value) in _entries)
            {
                var r = positions[row];
                var c = positions[column];
                if (owner[row] is int interior)
                {
                    var patch = patches[interior];
                    if (owner[column].HasValue)
                        patch.AddInterior(r, c, value);
                    else
                        patch.AddCoupling(r, c, value);
                }
                else if (!owner[column].HasValue)
                    schur[r * shared.Count + c] += value;
            }

            var sharedValues = ReadEntries(rightHandSide, shared);
            var reductions = new List<PatchReduction>(patches.Count);
            foreach (var patch in patches.Values)
            {
                var status = patch.Eliminate(rightHandSide, schur, sharedValues, out var reduction);
                if (status != OrderedSolveStatus.Success)
                    return status;
                reductions.Add(reduction);
            }
            var sharedStatus = SolveDense(schur, sharedValues);
            if (sharedStatus != OrderedSolveStatus.Success)
                return sharedStatus;

            var values = new double[owner.Length];
            for (var i = 0; i < shared.Count; i++)
                values[shared[i]] = sharedValues[i];
            foreach (var reduction in reductions)
            {
                for (var i = 0; i < reduction.Coordinates.Count; i++)
                {
                    var value = reduction.Solution[i];
                    foreach (var (index, column) in reduction.Columns)
                        value -= column[i] * sharedValues[index];
                    if (!double.IsFinite(value))
                        return OrderedSolveStatus.BlockNonFinite;
                    values[reduction.Coordinates[i]] = value;
                }
            }
            values.AsSpan().CopyTo(solution);
            return OrderedSolveStatus.Success;
        }

        private int?[] PromoteCrossPatchCoordinates()
        {
            var result = (int?[])owners.Clone();
            // Read the original ownership for every pair. A promotion must not hide another coupling.
            foreach (var (row, column) in _entries.Keys)
            {
                if (owners[row] is int first && owners[column] is int second && first != second)
                {
                    result[row] = null;
                    result[column] = null;
                }
            }
            return result;
        }
    }

    private sealed class Patch
    {
        internal List<int> Coordinates { get; } = new();

        private readonly List<(int Row, int Column, double Value)> _interior = new();
        private readonly SortedDictionary<int, List<(int Row, double Value)>> _couplings = new();
        private int _bandwidth;

        internal void AddInterior(int row, int column, double value)
        {
            _interior.Add((row, column, value));
            _bandwidth = Math.Max(_bandwidth, Math.Abs(column - row));
        }

        internal void AddCoupling(int row, int column, double value)
        {
            if (!_couplings.TryGetValue(column, out var entries))
            {
                entries = new();
                _couplings.Add(column, entries);
            }
            entries.Add((row, value));
        }

        internal OrderedSolveStatus Eliminate(ReadOnlySpan<double> rightHandSide, double[] schur, double[] shared,
            out PatchReduction reduction)
        {
            reduction = default;
            var band = new OrderedBandMatrix(Coordinates.Count, _bandwidth);
            foreach (var (row, column, value) in _interior)
                band.AddUpper(row, column, value);
            if (band.FactorPatch() is not { } factor)
                return OrderedSolveStatus.BandSingular;

            // A_kk⁻¹ b_k and A_kk⁻¹ A_kj reuse the same local factor.
            var local = ReadEntries(rightHandSide, Coordinates);
            if (!factor.Substitute(local))
                return OrderedSolveStatus.BandNonFinite;
            var columns = new List<(int Index, double[] Values)>(_couplings.Count);
            foreach (var (index, entries) in _couplings)
            {
                var column = new double[Coordinates.Count];
                foreach (var (row, value) in entries)
                    column[row] += value;
                if (!factor.Substitute(column))
                    return OrderedSolveStatus.BandNonFinite;
                columns.Add((index, column));
            }

            // The sparse dot products visit local indices in ascending order.
            foreach (var (row, entries) in _couplings)
            {
                shared[row] -= Dot(entries, local);
                foreach (var (column, resolved) in columns)
                    schur[row * shared.Length + column] -= Dot(entries, resolved);
            }
            reduction = new(Coordinates, local, columns);
            return OrderedSolveStatus.Success;
        }

        private static double Dot(List<(int Row, double Value)> entries, double[] values)
        {
            var result = 0d;
            foreach (var (row, value) in entries)
                result += value * values[row];
            return result;
        }
    }

    private readonly record struct PatchReduction(List<int> Coordinates, double[] Solution, List<(int Index, double[] Values)> Columns);

    private static double[] ReadEntries(ReadOnlySpan<double> values, List<int> coordinates)
    {
        var result = new double[coordinates.Count];
        for (var i = 0; i < result.Length; i++)
            result[i] = values[coordinates[i]];
        return result;
    }
}
