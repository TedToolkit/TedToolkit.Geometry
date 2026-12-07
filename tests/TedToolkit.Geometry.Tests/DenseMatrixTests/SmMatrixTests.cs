// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors my_test_matrix from tests/prog_test/src/smCurveTest.cpp, USD BRep v1.0.2.

using static TedToolkit.Geometry.Tests.GeometryAssert;

namespace TedToolkit.Geometry.Tests.DenseMatrixTests;

internal sealed class SmMatrixTests
{
    private static double[] Describe(DenseMatrix matrix)
    {
        var coefficients = new double[matrix.RowCount * matrix.ColumnCount];
        matrix.CopyTo(coefficients);
        return [matrix.RowCount, matrix.ColumnCount, .. coefficients];
    }

    private static double[] Describe(Vector3d vector) => [vector.X, vector.Y, vector.Z];
}
