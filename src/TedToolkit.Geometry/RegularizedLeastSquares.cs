// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/regularized_fit.rs.

namespace TedToolkit.Geometry;

/// <summary>Solves bounded dense least-squares systems with positive diagonal damping.</summary>
public static class RegularizedLeastSquares
{
    /// <summary>Minimizes the squared residual plus damping times the squared solution norm.</summary>
    /// <param name="coefficients">The finite coefficients in row-major order.</param>
    /// <param name="columnCount">The number of unknowns, from one through 768.</param>
    /// <param name="rightHandSide">One finite value per row, from one through 2,304 rows.</param>
    /// <param name="damping">The finite positive diagonal damping.</param>
    /// <param name="solution">Room for one value per unknown. Written on success and allowed to overlap the inputs.</param>
    /// <returns>True when the input is valid and the solved values are finite.</returns>
    /// <remarks>Assembles the smaller of the row and column systems. A Cholesky pivot at or below 1e-18 refuses the fit.</remarks>
    public static bool TrySolve(ReadOnlySpan<double> coefficients, int columnCount, ReadOnlySpan<double> rightHandSide,
        double damping, Span<double> solution)
    {
        var rows = rightHandSide.Length;
        if (columnCount is < 1 or > 768 || rows is < 1 or > 2304 || coefficients.Length != rows * columnCount ||
            solution.Length < columnCount || !(damping > 0 && double.IsFinite(damping)) ||
            !AllFinite(coefficients) || !AllFinite(rightHandSide))
            return false;

        var solveColumns = columnCount < rows;
        var order = Math.Min(rows, columnCount);
        var width = Math.Max(rows, columnCount);
        var vectors = coefficients;
        if (solveColumns)
        {
            var transposed = new double[coefficients.Length];
            for (var i = 0; i < rows; i++)
            for (var j = 0; j < columnCount; j++)
                transposed[j * rows + i] = coefficients[i * columnCount + j];
            vectors = transposed;
        }
        var lower = new double[order * order];
        var values = new double[order];
        for (var i = 0; i < order; i++)
        {
            var vector = vectors.Slice(i * width, width);
            for (var j = 0; j <= i; j++)
                lower[i * order + j] = Dot(vector, vectors.Slice(j * width, width));
            lower[i * order + i] += damping;
            values[i] = solveColumns ? Dot(vector, rightHandSide) : rightHandSide[i];
        }
        if (OrderedNormalEquations.SolveDense(lower, values, minimumPivot: 1e-18) != OrderedSolveStatus.Success)
            return false;
        if (solveColumns)
        {
            values.AsSpan().CopyTo(solution);
            return true;
        }

        // The row-space solution is lifted by the transpose of the original matrix.
        var lifted = new double[columnCount];
        for (var i = 0; i < rows; i++)
        for (var j = 0; j < columnCount; j++)
            lifted[j] += coefficients[i * columnCount + j] * values[i];
        if (!AllFinite(lifted))
            return false;
        lifted.AsSpan().CopyTo(solution);
        return true;
    }

    private static double Dot(ReadOnlySpan<double> first, ReadOnlySpan<double> second)
    {
        var value = 0d;
        for (var i = 0; i < first.Length; i++)
            value += first[i] * second[i];
        return value;
    }

    private static bool AllFinite(ReadOnlySpan<double> values)
    {
        foreach (var value in values)
            if (!double.IsFinite(value))
                return false;
        return true;
    }
}
