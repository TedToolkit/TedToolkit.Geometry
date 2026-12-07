// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from smgu_4x4Determinate and smgu_4x4Inverse, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Transform3d
{
    /// <summary>Inverts all homogeneous coefficients using the native determinant threshold.</summary>
    public bool TryInvert(out Transform3d inverse)
    {
        Span<double> matrix = stackalloc double[16];
        CopyRowVectorMatrixTo(matrix);
        var determinant = HomogeneousDeterminant(matrix);
        if (IsZero(determinant) || !double.IsFinite(determinant))
        {
            inverse = Identity;
            return false;
        }

        Span<double> result = stackalloc double[16];
        for (var row = 0; row < 4; row++)
        {
            for (var column = 0; column < 4; column++)
                result[4 * column + row] = Cofactor(matrix, row, column) / determinant;
        }

        inverse = FromRowVectorMatrix(result);
        return true;
    }

    private double Determinant()
    {
        Span<double> matrix = stackalloc double[16];
        CopyRowVectorMatrixTo(matrix);
        return HomogeneousDeterminant(matrix);
    }

    private static double HomogeneousDeterminant(ReadOnlySpan<double> matrix) =>
        matrix[0] * Cofactor(matrix, 0, 0) + matrix[1] * Cofactor(matrix, 0, 1)
        + matrix[2] * Cofactor(matrix, 0, 2) + matrix[3] * Cofactor(matrix, 0, 3);

    private static double Cofactor(ReadOnlySpan<double> matrix, int excludedRow, int excludedColumn)
    {
        Span<double> minor = stackalloc double[9];
        var index = 0;
        for (var row = 0; row < 4; row++)
        {
            if (row == excludedRow)
                continue;
            for (var column = 0; column < 4; column++)
            {
                if (column != excludedColumn)
                    minor[index++] = matrix[4 * row + column];
            }
        }

        var determinant = minor[0] * (minor[4] * minor[8] - minor[5] * minor[7])
                          + minor[1] * (minor[5] * minor[6] - minor[3] * minor[8])
                          + minor[2] * (minor[3] * minor[7] - minor[4] * minor[6]);
        return ((excludedRow + excludedColumn) & 1) == 0 ? determinant : -determinant;
    }
}
