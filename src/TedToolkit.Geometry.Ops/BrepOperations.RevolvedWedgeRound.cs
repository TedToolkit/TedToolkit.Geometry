// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the original cap cuts of the SolidCore revolved wedge round.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundRevolvedWedgeSelection(BrepRecord body,
        Brep? source, BrepEdgeRound round, CancellationToken token)
    {
        if (body.Faces is not { IsDefault: false, Length: 11 } || body.Edges.Length != 23 ||
            body.Vertices is not { IsDefault: false, Length: 14 } || body.Loops is not { IsDefault: false, Length: 13 })
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            return ExactRoundBuilder.TryRoundRevolvedWedge(source, round, 1e-8, token, out var result, out var made)
                ? TryPublishSelectedTorusRound(result, made, token) : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryPublishSelectedTorusRound(Brep rounded,
        BrepFaceId made, CancellationToken token)
    {
        var portable = BrepConverter.ToRecordWithRadialUses(rounded);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var read = BrepConverter.ToKernel(portable, validateTopology: true);
        if (read.GetFace(made).SurfaceLabel is not TorusFaceLabel ||
            !read.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !read.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        token.ThrowIfCancellationRequested();
        return (portable, [made]);
    }
}
