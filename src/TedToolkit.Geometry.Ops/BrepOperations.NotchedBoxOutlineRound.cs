// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundNotchedBoxOutlineSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds.Length != 4 || body.Faces is not { IsDefault: false, Length: 9 } ||
            body.Edges is not { IsDefault: false, Length: 21 } || body.Vertices is not { IsDefault: false, Length: 14 })
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            var source = BrepConverter.ToKernel(body, validateTopology: true);
            if (!source.TryRoundNotchedBoxOutline(rounds, 1e-8, token, out var clipped, out var made))
                return null;
            var portable = BrepConverter.ToRecordWithRadialUses(clipped);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            token.ThrowIfCancellationRequested();
            return (portable, made.ToImmutableArray());
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }
}
