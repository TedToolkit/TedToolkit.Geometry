// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular rail limit in SolidCore blend_corner/end.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static bool HasDPrismArcEndTopology(BrepRecord body) =>
        body.Faces is { IsDefault: false, Length: 8 } && body.Edges.Length == 18 &&
        body.Vertices is { IsDefault: false, Length: 12 } && body.Loops is { IsDefault: false, Length: 8 };

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundDPrismArcEndSelection(BrepRecord body,
        Brep? source, BrepEdgeRound round, CancellationToken token)
    {
        if (!HasDPrismArcEndTopology(body))
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            if (!ExactRoundBuilder.TryRoundDPrismArcEnd(source, round.Edge, round.Radius, 1e-8, out var result, out var made, token))
                return null;
            return TryPublishSelectedTorusRound(result, made, token);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static BrepSelectedRoundRefusal.ArcEndPastSideEdge? TryReadDPrismArcEndLimit(BrepRecord body, Brep? source,
        BrepEdgeRound round, CancellationToken token)
    {
        if (!HasDPrismArcEndTopology(body))
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            return ExactRoundBuilder.TryPrepareDPrismArcEndFit(source, round.Edge, round.Radius, 1e-8, out var fit, token) &&
                fit.Relation == ExactRoundBuilder.DPrismArcEndRelation.Beyond ? new(round.Edge, fit.FittingRadius) : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
