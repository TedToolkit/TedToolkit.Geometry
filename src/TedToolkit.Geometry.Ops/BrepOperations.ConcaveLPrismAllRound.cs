// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundAllConcaveLPrismSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds.Length != 18 || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (8, 18, 12))
            return null;
        var radius = rounds[0].Radius;
        foreach (var round in rounds)
            if (round.Radius != radius)
                return null;

        try
        {
            const double reach = 1e-8;
            var source = BrepConverter.ToKernel(body, validateTopology: true);
            if (!ExactRoundBuilder.TryRoundAllConcaveLPrismEdges(source, rounds, reach, token, out var result))
                return null;
            token.ThrowIfCancellationRequested();
            var record = BrepConverter.ToRecordWithRadialUses(result);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var faces = ImmutableArray.CreateBuilder<BrepFaceId>(30);
            for (var i = body.Faces.Length; i < record.Faces.Length; i++)
                faces.Add(new(i));
            return (record, faces.MoveToImmutable());
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }
}
