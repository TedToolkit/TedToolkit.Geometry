// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmMatrix::SVDecompose, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class DenseMatrix
{
    /// <summary>Computes the thin singular value decomposition of a nonempty matrix with at least as many rows as columns.</summary>
    /// <param name="decomposition">The immutable factors on success, or <see langword="null"/> on failure.</param>
    /// <returns>Whether the matrix shape is supported and the iteration produced usable factors.</returns>
    /// <remarks>The source matrix is preserved. The factors retain the iteration's order.</remarks>
    public bool TryFactorSvd([NotNullWhen(true)] out SingularValueDecomposition? decomposition)
    {
        decomposition = null;
        if (ColumnCount == 0 || RowCount < ColumnCount)
            return false;

        return SingularValueDecomposition.TryCreate(Clone(), out decomposition);
    }
}
