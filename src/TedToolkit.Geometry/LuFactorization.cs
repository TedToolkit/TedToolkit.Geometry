// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmMatrix::LUDecompose and SolveWithLUMatrix, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The result of factoring or solving a dense linear system.</summary>
public enum LinearSolveStatus
{
    /// <summary>The operation completed successfully.</summary>
    Success,

    /// <summary>A small pivot was replaced by the signed SMLib tolerance.</summary>
    RegularizedPivot,

    /// <summary>A row or diagonal was too small to solve the system.</summary>
    Singular,

    /// <summary>The matrix or vector dimensions are incompatible with the operation.</summary>
    InvalidDimensions,
}

/// <summary>An immutable snapshot of the packed lower and upper factors and sequential row pivots.</summary>
public sealed class LuFactorization
{
    private const double EffectiveZero = 1e-12;
    internal const int MaximumOrder = 1000;
    private readonly double[] _packed;
    private readonly int[] _pivots;

    private LuFactorization(double[] packed, int[] pivots)
    {
        _packed = packed;
        _pivots = pivots;
    }

    /// <summary>The order of the factored square matrix.</summary>
    public int Order => _pivots.Length;

    /// <summary>Copies the row-major factors, with unit lower diagonal implicit and upper diagonal explicit.</summary>
    /// <exception cref="ArgumentException">The destination has fewer than order squared entries.</exception>
    public void CopyPackedFactorsTo(Span<double> destination) => _packed.AsSpan().CopyTo(destination);

    /// <summary>Copies the zero-based row swapped with each diagonal row, in elimination order.</summary>
    /// <exception cref="ArgumentException">The destination has fewer entries than the factorization order.</exception>
    public void CopyPivotRowsTo(Span<int> destination) => _pivots.AsSpan().CopyTo(destination);

    /// <summary>Solves a right-hand side with the stored factors using forward and backward substitution.</summary>
    /// <remarks>
    /// Source and destination may overlap. This returns the substitution status.
    /// The original decomposition status identifies any regularized pivot.
    /// </remarks>
    public LinearSolveStatus Solve(ReadOnlySpan<double> rightHandSide, Span<double> solution)
    {
        var size = Order;
        if (rightHandSide.Length != size || solution.Length < size)
            return LinearSolveStatus.InvalidDimensions;

        rightHandSide.CopyTo(solution);
        var firstNonzero = -1;
        for (var row = 0; row < size; row++)
        {
            var pivot = _pivots[row];
            var sum = solution[pivot];
            solution[pivot] = solution[row];
            if (firstNonzero >= 0)
            {
                for (var column = firstNonzero; column < row; column++)
                    sum -= _packed[row * size + column] * solution[column];
            }
            else if (sum != 0)
            {
                firstNonzero = row;
            }
            solution[row] = sum;
        }

        for (var row = size - 1; row >= 0; row--)
        {
            var sum = solution[row];
            for (var column = row + 1; column < size; column++)
                sum -= _packed[row * size + column] * solution[column];
            var diagonal = _packed[row * size + row];
            if (Math.Abs(diagonal) < EffectiveZero)
                return LinearSolveStatus.Singular;
            solution[row] = sum / diagonal;
        }
        return LinearSolveStatus.Success;
    }

    internal static LinearSolveStatus Create(ReadOnlySpan<double> coefficients, int size, out LuFactorization? factorization)
    {
        factorization = null;
        var scale = new double[size];
        for (var row = 0; row < size; row++)
        {
            var maximum = 0.0;
            foreach (var coefficient in coefficients.Slice(row * size, size))
            {
                if (Math.Abs(coefficient) > maximum)
                    maximum = Math.Abs(coefficient);
            }
            if (maximum < EffectiveZero)
                return LinearSolveStatus.Singular;
            scale[row] = 1 / maximum;
        }

        var packed = coefficients.ToArray();
        var pivots = new int[size];
        var status = LinearSolveStatus.Success;
        for (var column = 0; column < size; column++)
        {
            for (var row = 0; row < column; row++)
                UpdateCoefficient(packed, size, row, column, row);

            var highest = 0.0;
            var pivot = 0;
            for (var row = column; row < size; row++)
            {
                var coefficient = UpdateCoefficient(packed, size, row, column, column);
                var score = scale[row] * Math.Abs(coefficient);
                if (score >= highest)
                {
                    highest = score;
                    pivot = row;
                }
            }

            if (pivot != column)
            {
                DenseMatrix.SwapCoefficients(packed.AsSpan(pivot * size, size), packed.AsSpan(column * size, size));
                scale[pivot] = scale[column];
            }
            pivots[column] = pivot;
            ref var diagonal = ref packed[column * size + column];
            if (Math.Abs(diagonal) < EffectiveZero)
            {
                diagonal = diagonal > 0 ? EffectiveZero : -EffectiveZero;
                status = LinearSolveStatus.RegularizedPivot;
            }

            var reciprocal = 1 / diagonal;
            for (var row = column + 1; row < size; row++)
                packed[row * size + column] *= reciprocal;
        }

        factorization = new(packed, pivots);
        return status;
    }

    private static double UpdateCoefficient(double[] packed, int size, int row, int column, int termCount)
    {
        var offset = row * size;
        var value = packed[offset + column];
        for (var k = 0; k < termCount; k++)
            value -= packed[offset + k] * packed[k * size + column];
        packed[offset + column] = value;
        return value;
    }
}
