// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundConsumedPlatePairSelection(
        BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var a, var b] || a.Radius != b.Radius || body.Faces is not { IsDefault: false, Length: 8 } ||
            body.Edges is not { IsDefault: false, Length: 18 } || body.Vertices is not { IsDefault: false, Length: 12 })
            return null;

        token.ThrowIfCancellationRequested();
        try
        {
            var source = BrepConverter.ToKernel(body, validateTopology: true);
            if (!TryOrder(source, a, b, token, out var result, out var first, out var second) &&
                !TryOrder(source, b, a, token, out result, out first, out second))
                return null;
            var portable = BrepConverter.ToRecordWithRadialUses(result);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            token.ThrowIfCancellationRequested();
            ImmutableArray<BrepFaceId> faces = first.Index < second.Index ? [first, second] : [second, first];
            return (portable, faces);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }

        static bool TryOrder(Brep source, BrepEdgeRound first, BrepEdgeRound second, CancellationToken token,
            [NotNullWhen(true)] out Brep? result, out BrepFaceId firstFace, out BrepFaceId secondFace)
        {
            result = null;
            secondFace = default;
            const double tolerance = 1e-8;
            return source.TryRoundConsumedPlanarWallThroughBores(first, tolerance, token, out var provisional, out firstFace) &&
                provisional.TryContinueConsumedPlateRound(second, firstFace, tolerance, token, out result, out secondFace);
        }
    }
}
