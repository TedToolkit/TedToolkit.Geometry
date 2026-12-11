// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the selected two-pass rollover in solidcore-ops/src/blend.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundPlanarLedgeRolloverSelection(
        BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var first, var second] || body.Faces is not { IsDefault: false, Length: 9 } ||
            body.Vertices.IsDefault || body.Loops is not { IsDefault: false, Length: 9 })
            return null;

        var convexFirst = first.Radius == second.Radius;
        if ((body.Edges.Length, body.Vertices.Length) != (convexFirst ? (21, 14) : (20, 13)) ||
            body.Edges[first.Edge.Index] is not { StartVertex: int a, EndVertex: int b } ||
            body.Edges[second.Edge.Index] is not { StartVertex: int c, EndVertex: int d } ||
            a == b || c == d || (a == c || a == d) == (b == c || b == d))
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            var tolerance = convexFirst ? Math.Min(1e-8, source.Tolerance) : Math.Min(5e-7, source.Tolerance / 20);
            var built = convexFirst
                ? ExactRoundBuilder.TryRoundThreeEdgeStairSecond(source, first, second, tolerance, token, out var rounded, out var faces)
                : ExactRoundBuilder.TryAssemblePlanarLedgeRollover(source, first, second, tolerance, token, out rounded, out faces);
            if (!built || rounded is null)
                return null;
            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            BrepConverter.ValidateRecord(record);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var readback = BrepConverter.ToKernel(record, validateTopology: true);
            if (!readback.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !readback.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return null;
            token.ThrowIfCancellationRequested();
            return (record, [.. faces]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
