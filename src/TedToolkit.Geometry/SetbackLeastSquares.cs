// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the setback Householder solver in SolidCore's blend/blend_setback.rs.

namespace TedToolkit.Geometry;

internal static class SetbackLeastSquares
{
    internal static double[]? Solve(DenseMatrix matrix, Span<double> right, double tolerance)
    {
        var rows = matrix.RowCount;
        var columns = matrix.ColumnCount;
        if (rows < columns)
            return null;
        var reflection = new double[rows];
        var maximum = 0d;
        for (var k = 0; k < columns; k++)
        {
            var magnitude = 0d;
            for (var i = k; i < rows; i++)
            {
                var entry = matrix[i, k];
                reflection[i] = entry;
                magnitude += entry * entry;
            }
            var length = Math.Sqrt(magnitude);
            if (!(length > 0) || !double.IsFinite(length))
                return null;
            reflection[k] -= reflection[k] > 0 ? -length : length;
            var squared = 0d;
            for (var i = k; i < rows; i++)
                squared += reflection[i] * reflection[i];
            if (squared > 0)
            {
                for (var j = k; j < columns; j++)
                {
                    var dot = 0d;
                    for (var i = k; i < rows; i++)
                        dot += reflection[i] * matrix[i, j];
                    var scale = 2 * dot / squared;
                    for (var i = k; i < rows; i++)
                        matrix[i, j] -= scale * reflection[i];
                }
                var rhsDot = 0d;
                for (var i = k; i < rows; i++)
                    rhsDot += reflection[i] * right[i];
                var rhsScale = 2 * rhsDot / squared;
                for (var i = k; i < rows; i++)
                    right[i] -= rhsScale * reflection[i];
            }
            maximum = Math.Max(maximum, Math.Abs(matrix[k, k]));
        }

        var solution = new double[columns];
        for (var i = columns - 1; i >= 0; i--)
        {
            var pivot = matrix[i, i];
            if (!(Math.Abs(pivot) > tolerance * maximum))
                return null;
            var value = right[i];
            for (var j = i + 1; j < columns; j++)
                value -= matrix[i, j] * solution[j];
            solution[i] = value / pivot;
        }
        return solution;
    }
}
