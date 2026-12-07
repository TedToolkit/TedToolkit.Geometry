// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors SmMatrix::UnitTest from source/SMLib/src/SmMatrix.cpp, USD BRep v1.0.2.

using static TedToolkit.Geometry.Tests.GeometryAssert;

namespace TedToolkit.Geometry.Tests.DenseMatrixTests;

internal sealed class SingularValueDecompositionTests
{
    private static double[] Describe(SingularValueDecomposition factors) =>
        [.. Describe(factors.GetLeftVectors()), .. factors.SingularValues, .. Describe(factors.GetRightVectors())];

    private static double[] Describe(DenseMatrix matrix)
    {
        var coefficients = new double[matrix.RowCount * matrix.ColumnCount];
        matrix.CopyTo(coefficients);
        return [matrix.RowCount, matrix.ColumnCount, .. coefficients];
    }
}
