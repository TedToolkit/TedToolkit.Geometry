// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/contact.rs::Body::penetration.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Encloses the greatest penetration of either recorded boundary inside the other solid.</summary>
    /// <param name="first">The first manifold solid.</param>
    /// <param name="second">The other manifold solid.</param>
    /// <param name="tolerance">The finite positive contact threshold, in model units.</param>
    /// <param name="remainingWork">The available poll count. On return or failure, receives the unspent count.</param>
    /// <param name="cancellationToken">Cancels the query, taking priority over the local work limit.</param>
    /// <returns>A depth bracket, possibly unresolved, or null for an unsupported procedural definition.</returns>
    /// <exception cref="BrepPenetrationWorkLimitException">The next poll would exceed the work allowance.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or poll count is invalid.</exception>
    /// <exception cref="InvalidOperationException">A body is not a manifold solid.</exception>
    /// <exception cref="OperationCanceledException">The caller requested cancellation.</exception>
    public static BrepPenetrationDepth? GetPenetrationDepth(BrepRecord first, BrepRecord second, double tolerance,
        ref int remainingWork, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentOutOfRangeException.ThrowIfNegative(remainingWork);
        var work = new NativePreparedBrepContact.PenetrationWork(remainingWork, cancellationToken);
        try
        {
            work.Poll();
            var a = BrepConverter.ToKernel(first);
            work.Poll();
            var b = ReferenceEquals(first, second) ? a : BrepConverter.ToKernel(second);
            return NativePreparedBrepContact.Penetration(a, b, tolerance, work);
        }
        finally
        {
            remainingWork = work.Remaining;
        }
    }
}
