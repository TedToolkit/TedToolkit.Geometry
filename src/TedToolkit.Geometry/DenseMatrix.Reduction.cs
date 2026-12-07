// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the rank, row reduction, and homogeneous solve operations in SmMatrix.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class DenseMatrix
{
    /// <summary>Returns the row rank computed by SMLib's row-echelon procedure.</summary>
    public int GetRank() => Clone().ReduceRows(EffectiveZero);

    /// <summary>Returns a row-echelon copy, with pivots selected from the first eligible row in each column.</summary>
    public DenseMatrix ToRowEchelon(out int rank, double tolerance = EffectiveZero)
    {
        var result = Clone();
        rank = result.ReduceRows(tolerance);
        return result;
    }

    /// <summary>Runs the native homogeneous solver for a square matrix of rank one below its order.</summary>
    /// <remarks>
    /// An order-one matrix with a zero pivot yields the unit vector directly.
    /// When the solver rejects every reduced solution, it reports success with an empty array.
    /// </remarks>
    public bool TrySolveHomogeneous(out double[] solution)
    {
        solution = [];
        if (RowCount != ColumnCount || RowCount == 0 || GetRank() != RowCount - 1)
            return false;
        if (RowCount == 1)
        {
            solution = [1];
            return true;
        }

        var reduced = new DenseMatrix(RowCount - 1, ColumnCount - 1);
        var rightHandSide = new double[reduced.RowCount];
        var candidate = new double[reduced.RowCount];
        for (var drop = 0; drop < RowCount; drop++)
        {
            var total = BuildPrincipalMinor(drop, reduced, rightHandSide);
            if (total < EffectiveZero)
            {
                var value = Math.Abs(this[drop, drop]) > EffectiveZero ? 0.0 : 1.0;
                if (reduced.RowCount == 1)
                {
                    solution = [value, value];
                    return true;
                }

                if (reduced.TrySolveHomogeneous(out var inner))
                {
                    solution = InsertVariable(inner, drop, value);
                    return true;
                }
            }

            if (reduced.Solve(rightHandSide, candidate) != LinearSolveStatus.Success)
                continue;
            var accepted = true;
            foreach (var component in candidate)
            {
                if (Math.Abs(component) > 2)
                {
                    accepted = false;
                    break;
                }
            }
            if (accepted)
            {
                solution = InsertVariable(candidate, drop, 1);
                return true;
            }
        }
        return true;
    }

    private int ReduceRows(double tolerance)
    {
        var rank = 0;
        for (var column = 0; column < ColumnCount && rank < RowCount; column++)
        {
            var pivot = rank;
            while (pivot < RowCount && !(Math.Abs(this[pivot, column]) > tolerance))
                pivot++;
            if (pivot == RowCount)
                continue;

            var pivotRow = GetRowSpan(rank);
            if (pivot != rank)
                SwapCoefficients(pivotRow[column..], GetRowSpan(pivot)[column..]);

            for (var row = rank + 1; row < RowCount; row++)
            {
                var values = GetRowSpan(row);
                var multiple = values[column] / pivotRow[column];
                values[column] = 0;
                for (var remaining = column + 1; remaining < ColumnCount; remaining++)
                    values[remaining] -= multiple * pivotRow[remaining];
            }
            rank++;
        }
        return rank;
    }

    private double BuildPrincipalMinor(int drop, DenseMatrix minor, Span<double> rightHandSide)
    {
        var total = 0.0;
        var targetRow = 0;
        for (var row = 0; row < RowCount; row++)
        {
            if (row == drop)
                continue;
            var source = GetRowSpan(row);
            var target = minor.GetRowSpan(targetRow);
            source[..drop].CopyTo(target);
            source[(drop + 1)..].CopyTo(target[drop..]);
            rightHandSide[targetRow++] = -source[drop];
            total += Math.Abs(source[drop]);
        }
        return total;
    }

    private static double[] InsertVariable(ReadOnlySpan<double> reduced, int index, double value)
    {
        var result = new double[Math.Max(reduced.Length, index) + 1];
        var prefix = Math.Min(index, reduced.Length);
        reduced[..prefix].CopyTo(result);
        reduced[prefix..].CopyTo(result.AsSpan(index + 1));
        result[index] = value;
        return result;
    }
}
