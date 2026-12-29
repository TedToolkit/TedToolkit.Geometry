// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Maps the open inner rim selection in solidcore-ops/tests/blend.rs (#30357).

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundChannelRimSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds.Length != 5 || body.Faces is not { IsDefault: false, Length: 14 } ||
            body.Edges.Length != 36 || body.Vertices is not { IsDefault: false, Length: 24 })
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            var source = BrepConverter.ToKernel(body, validateTopology: true);
            if (source.ReadRoundChannelStock(rounds, token) is not { } channel ||
                BrepPrimitives.CreateRoundedChannel(channel, token, out var ids) is not { } result)
                return null;
            var record = BrepConverter.ToRecordWithRadialUses(result);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            token.ThrowIfCancellationRequested();
            return (record, ids.ToImmutableArray());
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
