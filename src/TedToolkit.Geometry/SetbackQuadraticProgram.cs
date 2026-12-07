// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the dual active-set and streamed row solvers in SolidCore's blend/blend_setback/qp.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

internal enum SetbackQuadraticStatus
{
    Solved,
    ProvenInfeasible,
    Undetermined,
    NonPositiveDefinite,
}

internal readonly record struct SetbackQuadraticResult(SetbackQuadraticStatus Status, double[]? Solution = null);

internal readonly record struct SetbackQuadraticWork(long Materializations, int PeakRowsHeld, long Steps);

// Each slot must produce the same row on every read. A skipped slot has no constraint.
internal abstract class SetbackConstraintSource(int slotCount)
{
    internal int SlotCount { get; } = slotCount;
    internal virtual long Materializations => 0;

    internal abstract bool TryRead(int slot, Span<double> coefficients, out double lowerBound);

    // A derived scan may skip materialization where a bound proves a row satisfied.
    internal virtual void FindViolations(ReadOnlySpan<double> solution, double tolerance, ReadOnlySpan<bool> selected,
        bool accountForRounding, Span<double> scratch, List<(double Slack, int Slot)> violations)
    {
        for (var slot = 0; slot < SlotCount; slot++)
        {
            if (selected[slot] || !TryRead(slot, scratch, out var lowerBound))
                continue;
            var slack = SetbackQuadraticProgram.GetSlack(scratch, lowerBound, solution, accountForRounding);
            if (slack < -tolerance)
                violations.Add((slack, slot));
        }
    }
}

internal static class SetbackQuadraticProgram
{
    private const int RowBlock = 2000;
    private const int MaximumBlocks = 200;
    private const double DirectionThreshold = 1e-14;
    internal const double MachineEpsilon = 2.2204460492503131e-16;

    internal static SetbackQuadraticResult Solve(DenseMatrix hessian, ReadOnlySpan<double> linear,
        DenseMatrix rows, double[] lowerBounds, double tolerance, bool accountForRounding, out SetbackQuadraticWork work)
    {
        if (rows.RowCount != lowerBounds.Length || rows.ColumnCount != linear.Length)
            throw new ArgumentException("The constraint matrix must match the bounds and the number of variables.", nameof(rows));
        return Solve(hessian, linear, new StoredConstraints(rows, lowerBounds), tolerance, accountForRounding, out work);
    }

    // Minimizes yᵀ G y / 2 + gᵀ y over rows cᵀ y ≥ b. Curved fills use a
    // rounding-aware scan and continue the same dual state as new rows arrive.
    internal static SetbackQuadraticResult Solve(DenseMatrix hessian, ReadOnlySpan<double> linear,
        SetbackConstraintSource rows, double tolerance, bool accountForRounding, out SetbackQuadraticWork work)
    {
        var order = linear.Length;
        if (hessian.RowCount != order || hessian.ColumnCount != order)
            throw new ArgumentException("The Hessian must be square and match the number of variables.", nameof(hessian));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        work = default;
        var initial = ActiveSet.TryCreate(hessian, linear);
        if (initial is null)
            return new(SetbackQuadraticStatus.NonPositiveDefinite);

        var buildsBefore = rows.Materializations;
        long steps = 1; // The empty working set has already completed its feasibility scan.
        var selected = new bool[rows.SlotCount];
        var coefficients = new List<double>();
        var lowerBounds = new List<double>();
        var violations = new List<(double Slack, int Slot)>();
        var scratch = new double[order];
        var solution = initial.Values;
        for (var block = 0; block < MaximumBlocks; block++)
        {
            violations.Clear();
            rows.FindViolations(solution, tolerance, selected, accountForRounding, scratch, violations);
            if (violations.Count == 0)
            {
                work = new(rows.Materializations - buildsBefore, lowerBounds.Count, steps);
                return new(SetbackQuadraticStatus.Solved, solution);
            }

            // Tuple order breaks a slack tie by source slot, including across block boundaries.
            violations.Sort();
            var batchCount = Math.Min(violations.Count, RowBlock);
            for (var i = 0; i < batchCount; i++)
            {
                var slot = violations[i].Slot;
                if (selected[slot] || !rows.TryRead(slot, scratch, out var lowerBound))
                    throw new InvalidOperationException("The constraint source did not preserve its reported rows.");
                selected[slot] = true;
                coefficients.AddRange(scratch);
                lowerBounds.Add(lowerBound);
            }

            var state = accountForRounding ? initial : ActiveSet.TryCreate(hessian, linear)!;
            var status = state.SolveRows(CollectionsMarshal.AsSpan(coefficients), CollectionsMarshal.AsSpan(lowerBounds),
                tolerance, accountForRounding, ref steps);
            if (status != SetbackQuadraticStatus.Solved)
            {
                work = new(rows.Materializations - buildsBefore, lowerBounds.Count, steps);
                return new(status);
            }
            solution = state.Values;
        }

        work = new(rows.Materializations - buildsBefore, lowerBounds.Count, steps);
        return new(SetbackQuadraticStatus.Undetermined);
    }

    internal static double GetSlack(ReadOnlySpan<double> coefficients, double bound, ReadOnlySpan<double> solution,
        bool accountForRounding)
    {
        var slack = -bound;
        var magnitude = Math.Abs(bound);
        for (var i = 0; i < solution.Length; i++)
        {
            var term = coefficients[i] * solution[i];
            slack += term;
            if (accountForRounding)
                magnitude += Math.Abs(term);
        }
        return accountForRounding ? slack + (solution.Length + 1d) * MachineEpsilon * magnitude : slack;
    }

    private sealed class StoredConstraints(DenseMatrix rows, double[] lowerBounds) : SetbackConstraintSource(lowerBounds.Length)
    {
        private long _materializations;
        internal override long Materializations => _materializations;

        internal override bool TryRead(int slot, Span<double> coefficients, out double lowerBound)
        {
            _materializations++;
            rows.GetRowSpan(slot).CopyTo(coefficients);
            lowerBound = lowerBounds[slot];
            return true;
        }
    }

    private sealed class ActiveSet(DenseMatrix basis, double[] solution)
    {
        private readonly DenseMatrix _factor = new(solution.Length, solution.Length);
        private readonly double[] _direction = new double[solution.Length];
        private readonly double[] _displacement = new double[solution.Length];
        private readonly double[] _dualDirection = new double[solution.Length];
        private readonly List<int> _active = new(solution.Length);
        private readonly List<double> _multipliers = new(solution.Length);
        internal double[] Values { get; } = solution;

        internal static ActiveSet? TryCreate(DenseMatrix hessian, ReadOnlySpan<double> linear)
        {
            var order = linear.Length;
            var cholesky = new DenseMatrix(order, order);
            for (var column = 0; column < order; column++)
            {
                var diagonal = hessian[column, column];
                for (var k = 0; k < column; k++)
                    diagonal -= cholesky[column, k] * cholesky[column, k];
                if (!(diagonal > 0))
                    return null;
                cholesky[column, column] = Math.Sqrt(diagonal);
                for (var row = column + 1; row < order; row++)
                {
                    var value = hessian[row, column];
                    for (var k = 0; k < column; k++)
                        value -= cholesky[row, k] * cholesky[column, k];
                    cholesky[row, column] = value / cholesky[column, column];
                }
            }

            // The starting basis J = L⁻ᵀ satisfies Jᵀ G J = I.
            var basis = new DenseMatrix(order, order);
            for (var column = 0; column < order; column++)
            for (var row = order - 1; row >= 0; row--)
            {
                var value = row == column ? 1d : 0d;
                for (var k = row + 1; k < order; k++)
                    value -= cholesky[k, row] * basis[k, column];
                basis[row, column] = value / cholesky[row, row];
            }

            var projected = new double[order];
            var solution = new double[order];
            for (var column = 0; column < order; column++)
            for (var row = 0; row < order; row++)
                projected[column] += basis[row, column] * linear[row];
            for (var row = 0; row < order; row++)
            for (var column = 0; column < order; column++)
                solution[row] -= basis[row, column] * projected[column];
            return new(basis, solution);
        }

        internal SetbackQuadraticStatus SolveRows(ReadOnlySpan<double> coefficients, ReadOnlySpan<double> bounds,
            double tolerance, bool accountForRounding, ref long steps)
        {
            var maximumSteps = 50L * (bounds.Length + (long)Values.Length) + 1000;
            for (long step = 0; step < maximumSteps; step++)
            {
                steps++;
                var candidate = -1;
                var worst = -tolerance;
                for (var row = 0; row < bounds.Length; row++)
                {
                    var slack = GetSlack(ReadRow(coefficients, row), bounds[row], Values, accountForRounding);
                    if (slack < worst)
                    {
                        worst = slack;
                        candidate = row;
                    }
                }
                if (candidate < 0)
                    return SetbackQuadraticStatus.Solved;

                var status = Satisfy(coefficients, bounds, candidate);
                if (status != SetbackQuadraticStatus.Solved)
                    return status;
            }
            return SetbackQuadraticStatus.Undetermined;
        }

        private SetbackQuadraticStatus Satisfy(ReadOnlySpan<double> coefficients, ReadOnlySpan<double> bounds, int candidate)
        {
            var row = ReadRow(coefficients, candidate);
            var order = Values.Length;
            var candidateMultiplier = 0d;
            while (true)
            {
                var count = _active.Count;
                var displacementSize = ReadDirections(row, count);
                var dualStep = double.PositiveInfinity;
                var leaving = -1;
                for (var i = 0; i < count; i++)
                {
                    var rate = _dualDirection[i];
                    if (!(rate > 0))
                        continue;
                    var limit = _multipliers[i] / rate;
                    if (limit < dualStep)
                    {
                        dualStep = limit;
                        leaving = i;
                    }
                }

                var alongNormal = 0d;
                for (var i = 0; i < order; i++)
                    alongNormal += _displacement[i] * row[i];
                var primalStep = displacementSize > DirectionThreshold && alongNormal > 0
                    ? -GetSlack(row, bounds[candidate], Values, accountForRounding: false) / alongNormal
                    : double.PositiveInfinity;
                var step = Math.Min(dualStep, primalStep);
                if (double.IsPositiveInfinity(step))
                    return displacementSize <= DirectionThreshold && ProvesContradiction(coefficients, bounds, candidate)
                        ? SetbackQuadraticStatus.ProvenInfeasible : SetbackQuadraticStatus.Undetermined;

                if (!double.IsPositiveInfinity(primalStep))
                    for (var i = 0; i < order; i++)
                        Values[i] += step * _displacement[i];
                for (var i = 0; i < count; i++)
                    _multipliers[i] -= step * _dualDirection[i];
                candidateMultiplier += step;

                if (step == primalStep)
                    return TryAddConstraint(candidate, candidateMultiplier) ? SetbackQuadraticStatus.Solved : SetbackQuadraticStatus.Undetermined;
                if (leaving < 0)
                    return SetbackQuadraticStatus.Undetermined;
                RemoveConstraint(leaving);
            }
        }

        private ReadOnlySpan<double> ReadRow(ReadOnlySpan<double> coefficients, int row) =>
            coefficients.Slice(row * Values.Length, Values.Length);

        private double ReadDirections(ReadOnlySpan<double> candidate, int count)
        {
            var order = Values.Length;
            for (var column = 0; column < order; column++)
            {
                var value = 0d;
                for (var row = 0; row < order; row++)
                    value += basis[row, column] * candidate[row];
                _direction[column] = value;
            }

            // The free columns of J give the primal direction. The active
            // columns give the dual direction through the triangular factor R.
            var size = 0d;
            for (var row = 0; row < order; row++)
            {
                var value = 0d;
                for (var column = count; column < order; column++)
                    value += basis[row, column] * _direction[column];
                _displacement[row] = value;
                size = Math.Max(size, Math.Abs(value));
            }
            for (var row = count - 1; row >= 0; row--)
            {
                var value = _direction[row];
                for (var column = row + 1; column < count; column++)
                    value -= _factor[row, column] * _dualDirection[column];
                _dualDirection[row] = value / _factor[row, row];
            }
            return size;
        }

        private bool ProvesContradiction(ReadOnlySpan<double> coefficients, ReadOnlySpan<double> bounds, int candidate)
        {
            // Check n_p = N_A r on the original rows. With r <= 0 the active
            // lower bounds give an upper bound on n_p · y for every feasible y.
            var row = ReadRow(coefficients, candidate);
            var residual = 0d;
            for (var k = 0; k < row.Length; k++)
            {
                var value = row[k];
                for (var i = 0; i < _active.Count; i++)
                    value -= _dualDirection[i] * ReadRow(coefficients, _active[i])[k];
                residual = Math.Max(residual, Math.Abs(value));
            }
            var scale = 1d;
            var bound = 0d;
            for (var i = 0; i < _active.Count; i++)
            {
                bound += _dualDirection[i] * bounds[_active[i]];
                scale = Math.Max(scale, Math.Abs(_dualDirection[i]));
            }
            var required = bounds[candidate];
            return residual <= 1e-9 * scale && required - bound > 1e-9 * (scale + Math.Abs(required));
        }

        private bool TryAddConstraint(int candidate, double multiplier)
        {
            var count = _active.Count;
            for (var column = Values.Length - 1; column > count; column--)
            {
                var (length, cosine, sine) = Givens(_direction[column - 1], _direction[column]);
                _direction[column - 1] = length;
                _direction[column] = 0;
                RotateBasis(column - 1, column, cosine, sine);
            }
            if (!(Math.Abs(_direction[count]) > DirectionThreshold))
                return false;
            for (var row = 0; row <= count; row++)
                _factor[row, count] = _direction[row];
            _active.Add(candidate);
            _multipliers.Add(multiplier);
            return true;
        }

        private void RemoveConstraint(int leaving)
        {
            _active.RemoveAt(leaving);
            _multipliers.RemoveAt(leaving);
            var count = _active.Count;
            for (var row = 0; row <= count; row++)
            {
                for (var column = leaving; column < count; column++)
                    _factor[row, column] = _factor[row, column + 1];
                _factor[row, count] = 0;
            }
            for (var row = leaving; row < count; row++)
            {
                var (length, cosine, sine) = Givens(_factor[row, row], _factor[row + 1, row]);
                _factor[row, row] = length;
                _factor[row + 1, row] = 0;
                for (var column = row + 1; column < count; column++)
                {
                    var a = _factor[row, column];
                    var b = _factor[row + 1, column];
                    _factor[row, column] = cosine * a + sine * b;
                    _factor[row + 1, column] = -sine * a + cosine * b;
                }
                RotateBasis(row, row + 1, cosine, sine);
            }
        }

        private void RotateBasis(int first, int second, double cosine, double sine)
        {
            for (var row = 0; row < Values.Length; row++)
            {
                var a = basis[row, first];
                var b = basis[row, second];
                basis[row, first] = cosine * a + sine * b;
                basis[row, second] = -sine * a + cosine * b;
            }
        }

        private static (double Length, double Cosine, double Sine) Givens(double a, double b)
        {
            var length = double.Hypot(a, b);
            return length == 0 ? (0, 1, 0) : (length, a / length, b / length);
        }
    }
}
