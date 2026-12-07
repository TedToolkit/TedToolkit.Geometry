// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the LU and inversion operations in SmMatrix.cpp, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class DenseMatrix
{
    /// <summary>Factors a square matrix through order 1000 using scaled row pivoting.</summary>
    /// <remarks>A factorization accompanies both success and a regularized-pivot warning.</remarks>
    public LinearSolveStatus FactorLu(out LuFactorization? factorization)
    {
        if (RowCount != ColumnCount || RowCount > LuFactorization.MaximumOrder)
        {
            factorization = null;
            return LinearSolveStatus.InvalidDimensions;
        }

        return LuFactorization.Create(_values, RowCount, out factorization);
    }

    /// <summary>Solves a square system, retaining the factorization warning when a pivot needed regularization.</summary>
    /// <remarks>The right-hand side and the destination may overlap.</remarks>
    public LinearSolveStatus Solve(ReadOnlySpan<double> rightHandSide, Span<double> solution)
    {
        if (rightHandSide.Length != RowCount || solution.Length < RowCount)
            return LinearSolveStatus.InvalidDimensions;

        var status = FactorLu(out var factorization);
        if (factorization is null)
            return status;
        var solved = factorization.Solve(rightHandSide, solution);
        return solved == LinearSolveStatus.Success ? status : solved;
    }

    /// <summary>Computes the inverse of a square matrix with valid, unregularized pivots.</summary>
    public bool TryInvert([NotNullWhen(true)] out DenseMatrix? inverse)
    {
        inverse = null;
        if (FactorLu(out var factorization) != LinearSolveStatus.Success || factorization is null)
            return false;

        var result = new DenseMatrix(RowCount, RowCount);
        var unitColumn = new double[RowCount];
        for (var column = 0; column < RowCount; column++)
        {
            unitColumn.AsSpan().Clear();
            unitColumn[column] = 1;
            if (factorization.Solve(unitColumn, unitColumn) != LinearSolveStatus.Success)
                return false;
            for (var row = 0; row < RowCount; row++)
                result._values[row * RowCount + column] = unitColumn[row];
        }
        inverse = result;
        return true;
    }
}
