// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundConsumedPlanarWallThroughBoresSelection(
        BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds is not [var round] || body.Faces is not { IsDefault: false, Length: 8 } ||
            body.Edges is not { IsDefault: false, Length: 18 } || body.Vertices is not { IsDefault: false, Length: 12 })
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            var source = BrepConverter.ToKernel(body, validateTopology: true);
            if (!source.TryRoundConsumedPlanarWallThroughBores(round, 1e-8, cancellationToken, out var result, out var made))
                return null;
            var portable = BrepConverter.ToRecordWithRadialUses(result);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            return (portable, [made]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }
}
