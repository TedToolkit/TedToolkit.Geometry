// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the null-space motion in SolidCraft's crates/sketch/src/cursor.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private readonly record struct FeasiblePointMotion(SketchPointTarget2d Target, double MaximumStep, EditBranches Branches);

    private static List<double[]> BuildMotionBasis(ComponentJacobian jacobian, CancellationToken cancellationToken)
    {
        var columns = jacobian.ColumnCount;
        var inverseScales = new double[columns];
        Array.Fill(inverseScales, 1);
        // Equilibrate columns before rows so a short angular reference cannot hide
        // the derivatives on the line it measures.
        if (jacobian.SparseRows is { } sparse)
        {
            foreach (var (support, values) in sparse)
                for (var index = 0; index < support.Length; index++)
                    inverseScales[support[index]] = Math.Max(inverseScales[support[index]], Math.Abs(values[index]));
            InvertScales();
            foreach (var (support, values) in sparse)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var peak = 0d;
                for (var index = 0; index < support.Length; index++)
                {
                    values[index] *= inverseScales[support[index]];
                    peak = Math.Max(peak, Math.Abs(values[index]));
                }
                if (peak > 0)
                    for (var index = 0; index < support.Length; index++)
                        values[index] /= peak;
            }
        }
        else
        {
            var dense = jacobian.Matrix;
            var rows = dense.GetLength(0);
            for (var row = 0; row < rows; row++)
                for (var column = 0; column < columns; column++)
                    inverseScales[column] = Math.Max(inverseScales[column], Math.Abs(dense[row, column]));
            InvertScales();

            for (var row = 0; row < rows; row++)
            {
                var peak = 0d;
                for (var column = 0; column < columns; column++)
                {
                    dense[row, column] *= inverseScales[column];
                    peak = Math.Max(peak, Math.Abs(dense[row, column]));
                }
                if (peak > 0)
                    for (var column = 0; column < columns; column++)
                        dense[row, column] /= peak;
            }
        }

        if (AnalyzeComponentJacobian(jacobian, cancellationToken) is not { } analysis)
            return [];
        var freeCount = columns - analysis.Rank;
        // The optional tangent search keeps a dense orthogonal basis of the free directions.
        if ((long)columns * freeCount * freeCount > 100_000_000)
            return [];
        var basis = new List<double[]>(freeCount);
        for (var column = 0; column < columns; column++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (analysis.Pivoted[column])
                continue;

            var direction = new double[columns];
            direction[column] = inverseScales[column];
            for (var row = 0; row < analysis.Rank; row++)
            {
                var pivot = analysis.PivotColumns[row];
                direction[pivot] = -analysis.ReducedAt(jacobian.Dense, row, column) * inverseScales[pivot];
            }

            if (Orthogonalize(direction, basis))
                basis.Add(direction);
        }

        return basis;

        void InvertScales()
        {
            for (var column = 0; column < inverseScales.Length; column++)
                inverseScales[column] = 1 / inverseScales[column];
        }
    }

    private static bool Orthogonalize(double[] direction, List<double[]> basis)
    {
        for (var pass = 0; pass < 2; pass++)
        {
            foreach (var axis in basis)
            {
                var projection = 0d;
                for (var index = 0; index < direction.Length; index++)
                    projection += axis[index] * direction[index];

                for (var index = 0; index < direction.Length; index++)
                    direction[index] -= projection * axis[index];
            }
        }

        var length = Math.Sqrt(direction.Sum(value => value * value));
        if (!double.IsFinite(length) || length <= 1e-10)
            return false;

        for (var index = 0; index < direction.Length; index++)
            direction[index] /= length;
        return true;
    }

    private static double[] MotionTowardsTarget(List<double[]> basis, Func<double[], Vector2d> pointDerivative, Vector2d error)
    {
        if (basis.Count == 0)
            return [];

        var slopes = basis.Select(pointDerivative).ToArray();
        var xx = 0d;
        var xy = 0d;
        var yy = 0d;
        foreach (var slope in slopes)
        {
            xx += slope.X * slope.X;
            xy += slope.X * slope.Y;
            yy += slope.Y * slope.Y;
        }

        // Invert only the directions in which the point can move. The adjoint
        // maps that two-coordinate correction to its shortest tangent step.
        var high = 0.5 * (xx + yy + double.Hypot(xx - yy, 2 * xy));
        if (high <= 1e-12)
            return [];

        var low = Math.Max(0, (xx * yy - xy * xy) / high);
        var axis = xx >= yy ? new Vector2d(high - yy, xy) : new Vector2d(xy, high - xx);
        axis = axis.Length > 0 ? axis * (1 / axis.Length) : xx >= yy ? new(1, 0) : new(0, 1);
        var other = new Vector2d(-axis.Y, axis.X);
        var projection = axis * (axis.Dot(error) / high);
        if (low > high * 1e-8)
            projection += other * (other.Dot(error) / low);

        var step = new double[basis[0].Length];
        for (var index = 0; index < basis.Count; index++)
        {
            var magnitude = slopes[index].Dot(projection);
            for (var column = 0; column < step.Length; column++)
                step[column] += magnitude * basis[index][column];
        }

        return step;
    }
}
