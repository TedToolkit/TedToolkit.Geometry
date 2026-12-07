// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/hole_stacks.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Finds aligned openings across portable bodies.</summary>
public static class HoleStackOperations
{
    /// <summary>Finds coaxial openings through two or more touching bodies and returns the remaining selected bores.</summary>
    /// <param name="bodies">The body records, in the order used by the layer and bore indices.</param>
    /// <param name="options">The gap and axis tolerances and the diameter and shape filters.</param>
    /// <param name="cancellationToken">Cancels reading and arranging the bores.</param>
    /// <returns>All stacks and the matching bores outside those stacks.</returns>
    /// <remarks>Each layer uses the narrowest opening over its continuous stretch of one body.</remarks>
    /// <exception cref="ArgumentNullException">The body list or one of its records is null.</exception>
    /// <exception cref="InvalidOperationException">The query exceeds a face, bore count, or comparison limit.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static HoleStackResultRecord Find(IReadOnlyList<BrepRecord> bodies, HoleStackOptionsRecord options,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(bodies);
        cancellationToken.ThrowIfCancellationRequested();
        var byBody = new ImmutableArray<HoleStackBore>[bodies.Count];
        var count = 0;
        for (var i = 0; i < bodies.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var record = bodies[i];
            ArgumentNullException.ThrowIfNull(record);
            if (record.Faces.Length > 20_000)
                throw new InvalidOperationException("One hole stack body may have at most 20000 faces.");
            var bores = BrepConverter.ToKernel(record).GetHoleStackBores(cancellationToken);
            byBody[i] = bores.Where(bore => (options.IncludeSlots || !bore.Slot.HasValue) &&
                (options.DiameterRanges.IsDefaultOrEmpty ||
                    options.DiameterRanges.Any(range => range.Start <= bore.Diameter && bore.Diameter <= range.End))).ToImmutableArray();
            count += byBody[i].Length;
            if (count > 100_000)
                throw new InvalidOperationException("A hole stack query may include at most 100000 bores after filtering.");
        }
        return HoleStackConverter.ToRecord(HoleStacking.Arrange(byBody, HoleStackConverter.ToKernel(options), cancellationToken));
    }
}
