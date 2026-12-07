// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Body::check in solidcore-ops/src/check.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Checks the topology and geometry of a portable body.</summary>
    /// <param name="record">The body to reconstruct and check.</param>
    /// <param name="level">The depth of the geometry checks.</param>
    /// <param name="scope">The tolerance rules to use for the body.</param>
    /// <param name="cancellationToken">Cancels validation.</param>
    /// <returns>The structural and geometric findings of the reconstructed body.</returns>
    /// <remarks>Conversion checks the structure required to read the record. The body check then
    /// reports failed conditions on the reconstructed topology and geometry. The record is immutable.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The level or scope is unsupported.</exception>
    /// <exception cref="ArgumentException">A stored value or geometry definition prevents reconstruction.</exception>
    /// <exception cref="NotSupportedException">The record uses an unsupported representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static BrepValidationReport Check(BrepRecord record, BrepValidationLevel level = BrepValidationLevel.Basic,
        BrepToleranceScope scope = BrepToleranceScope.Body, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToKernel(record).CheckBrep(level, scope, cancellationToken);
    }
}
