// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the 3×3 determinant and eigenvalue operations in SmMatrix.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class DenseMatrix
{
    /// <summary>Computes the direct determinant expansion for a 3×3 matrix.</summary>
    public bool TryGetDeterminant3x3(out double determinant)
    {
        determinant = 0;
        if (RowCount != 3 || ColumnCount != 3)
            return false;

        var m = _values;
        determinant = m[0] * m[4] * m[8] - m[0] * m[5] * m[7] - m[1] * m[3] * m[8]
                    + m[1] * m[5] * m[6] + m[2] * m[3] * m[7] - m[2] * m[4] * m[6];
        return true;
    }

    /// <summary>Writes the real eigenvalues of a 3×3 matrix in ascending order.</summary>
    /// <remarks>The destination must have room for three values. Repeated roots follow the cubic solver's tolerance.</remarks>
    public bool TryGetEigenvalues3x3(Span<double> eigenvalues, out int count)
    {
        count = 0;
        if (eigenvalues.Length < 3 || !TryGetDeterminant3x3(out var determinant))
            return false;

        var m = _values;
        ReadOnlySpan<double> coefficients =
        [
            -determinant,
            m[8] * m[0] + m[8] * m[4] + m[0] * m[4] - m[5] * m[7] - m[1] * m[3] - m[2] * m[6],
            -(m[0] + m[4] + m[8]),
            1,
        ];
        count = PolynomialRoots.Solve(coefficients, eigenvalues);
        eigenvalues[..count].Sort();
        return true;
    }
}
