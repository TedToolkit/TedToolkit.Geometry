// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/measure.rs::Body::edge_trim_gap_bound.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Bounds the pointwise trim gap for every authored use of a portable edge.</summary>
    /// <param name="record">The portable body containing the edge and its face occurrences.</param>
    /// <inheritdoc cref="Brep.TryBoundEdgeTrimGap" path="/param[@name='edge' or @name='within' or @name='upperBound' or @name='cancellationToken']|/returns|/remarks|/exception"/>
    /// <exception cref="ArgumentNullException">The body record is null.</exception>
    /// <exception cref="ArgumentException">The body record has invalid topology or geometry.</exception>
    public static bool TryBoundEdgeTrimGap(BrepRecord record, BrepEdgeId edge, double within, out double upperBound,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToKernel(record, validateTopology: true).TryBoundEdgeTrimGap(edge, within, out upperBound, cancellationToken);
    }
}
