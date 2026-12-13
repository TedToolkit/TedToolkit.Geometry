// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the selected support-change corner in SolidCore's chord-rounded notch.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundNotchSupportBallSelection(BrepRecord body,
        Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds.Length != 4 || body.Faces is not { IsDefault: false, Length: 11 } || body.Edges.Length != 25 ||
            body.Vertices is not { IsDefault: false, Length: 16 } || body.Loops is not { IsDefault: false, Length: 11 })
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            if (!ExactRoundBuilder.TryRoundNotchSupportBall(source, rounds, 1e-8, token, out var rounded))
                return null;
            var portable = BrepConverter.ToRecordWithRadialUses(rounded);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var read = BrepConverter.ToKernel(portable, validateTopology: true);
            var firstAdded = source.Faces.Length;
            const int addedCount = 6;
            if (read.Faces.Length != firstAdded + addedCount ||
                !read.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !read.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return null;
            token.ThrowIfCancellationRequested();
            return (portable, [.. Enumerable.Range(firstAdded, addedCount).Select(index => new BrepFaceId(index))]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
