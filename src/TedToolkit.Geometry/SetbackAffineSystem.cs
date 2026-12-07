// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts affine_solutions in SolidCore's blend/blend_setback.rs.

namespace TedToolkit.Geometry;

internal sealed record SetbackAffineSystem(double[] Particular, DenseMatrix FreeDirections)
{
    internal double[] Evaluate(ReadOnlySpan<double> free)
    {
        if (free.Length != FreeDirections.RowCount)
            throw new ArgumentException("The number of free values must match the affine system.", nameof(free));
        var variables = (double[])Particular.Clone();
        for (var i = 0; i < free.Length; i++)
        {
            var direction = FreeDirections.GetRowSpan(i);
            for (var j = 0; j < variables.Length; j++)
                variables[j] += direction[j] * free[i];
        }
        return variables;
    }

    internal static SetbackAffineSystem? Solve(DenseMatrix equations, ReadOnlySpan<double> offsets, double tolerance)
    {
        if (equations.RowCount != offsets.Length)
            throw new ArgumentException("Every constraint needs one right-hand side.", nameof(offsets));
        var matrix = equations.Clone();
        var rhs = offsets.ToArray();
        var n = matrix.ColumnCount;
        var m = matrix.RowCount;
        for (var i = 0; i < m; i++)
        {
            var row = matrix.GetRowSpan(i);
            var scale = 0d;
            foreach (var value in row)
                scale = Math.Max(scale, Math.Abs(value));
            if (!(scale > 0))
                continue;
            for (var j = 0; j < n; j++)
                row[j] /= scale;
            rhs[i] /= scale;
        }

        var columns = Enumerable.Range(0, n).ToArray();
        var rank = 0;
        for (; rank < m && rank < n; rank++)
        {
            var pivotRow = rank;
            var pivotColumn = rank;
            var magnitude = 0d;
            for (var i = rank; i < m; i++)
            {
                var row = matrix.GetRowSpan(i);
                for (var j = rank; j < n; j++)
                {
                    var value = Math.Abs(row[j]);
                    if (!(value > magnitude))
                        continue;
                    magnitude = value;
                    pivotRow = i;
                    pivotColumn = j;
                }
            }
            if (!(magnitude > 1e-10))
                break;
            if (pivotRow != rank)
            {
                matrix.TrySwapRows(pivotRow, rank);
                (rhs[pivotRow], rhs[rank]) = (rhs[rank], rhs[pivotRow]);
            }
            if (pivotColumn != rank)
            {
                for (var i = 0; i < m; i++)
                {
                    var row = matrix.GetRowSpan(i);
                    (row[pivotColumn], row[rank]) = (row[rank], row[pivotColumn]);
                }
                (columns[pivotColumn], columns[rank]) = (columns[rank], columns[pivotColumn]);
            }
            var pivot = matrix.GetRowSpan(rank);
            for (var i = 0; i < m; i++)
            {
                if (i == rank)
                    continue;
                var row = matrix.GetRowSpan(i);
                var factor = row[rank] / pivot[rank];
                if (factor == 0)
                    continue;
                for (var j = rank; j < n; j++)
                    row[j] -= factor * pivot[j];
                rhs[i] -= factor * rhs[rank];
            }
        }
        for (var i = rank; i < m; i++)
            if (Math.Abs(rhs[i]) > tolerance)
                return null;

        var particular = new double[n];
        for (var i = 0; i < rank; i++)
            particular[columns[i]] = rhs[i] / matrix[i, i];
        var free = new DenseMatrix(n - rank, n);
        for (var f = rank; f < n; f++)
        {
            var direction = free.GetRowSpan(f - rank);
            direction[columns[f]] = 1;
            for (var i = 0; i < rank; i++)
                direction[columns[i]] = -matrix[i, f] / matrix[i, i];
        }
        return new(particular, free);
    }
}
