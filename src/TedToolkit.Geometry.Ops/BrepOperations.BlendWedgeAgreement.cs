// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable edges_share_wedge query in solidcore-ops/src/blend.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Determines whether the selected edges of a portable body share a blend wedge.</summary>
    /// <param name="body">The portable body containing the edges.</param>
    /// <param name="edges">The indices in the body's edge order.</param>
    /// <returns>True for an empty selection or when all edges can be measured and their midpoint outward-normal
    /// angles differ from the first angle by at most one millionth of a radian.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentException">The body record is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID is outside the portable body.</exception>
    /// <exception cref="ArithmeticException">A required geometric evaluation exceeds double precision.</exception>
    public static bool EdgesShareWedge(BrepRecord body, ReadOnlySpan<BrepEdgeId> edges)
    {
        ArgumentNullException.ThrowIfNull(body);
        return BrepConverter.ToKernel(body).EdgesShareWedge(edges);
    }
}
