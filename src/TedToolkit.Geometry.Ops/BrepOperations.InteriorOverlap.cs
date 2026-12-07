// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Body::interiors_disjoint in solidcore-ops/src/contact.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Determines whether two portable bodies share interior volume.</summary>
    /// <param name="first">The first closed manifold solid.</param>
    /// <param name="second">The second closed manifold solid.</param>
    /// <param name="cancellationToken">Cancels the comparison.</param>
    /// <returns>The proved relationship, or an undetermined result when the available proof is incomplete.</returns>
    /// <exception cref="ArgumentNullException">One of the bodies is null.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public static BrepInteriorOverlap ClassifyInteriorOverlap(BrepRecord first, BrepRecord second,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        cancellationToken.ThrowIfCancellationRequested();
        var a = BrepConverter.ToKernel(first);
        return a.ClassifyInteriorOverlap(ReferenceEquals(first, second) ? a : BrepConverter.ToKernel(second), cancellationToken);
    }
}
