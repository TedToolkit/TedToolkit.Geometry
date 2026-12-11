// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the selected constant rounds with separate Ends in solidcore-ops/src/blend.rs.

using System.Diagnostics.CodeAnalysis;
using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundPostFootSeparateEndSelection(
        BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (!IsPostFootSeparateEndSelection(body, rounds, token))
            return null;
        try
        {
            body.ValidateTopology(requireMatchingTrimParameters: true);
            var source = BrepConverter.ToKernel(body);
            var tolerance = Math.Min(5e-7, source.Tolerance / 20);
            if (!source.TryAssemblePostFootSeparateEnds(rounds[0], rounds[1], tolerance, token, out var rounded, out var faces) ||
                !TryValidatePostFootRoundRecord(rounded, token, out var record))
                return null;
            return (record, [.. faces]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static BrepSelectedRoundRefusal.SeparateEndRailLeavesFace? TryReadPostFootSeparateEndFit(
        BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds.Length != 4 && !IsPostFootSeparateEndSelection(body, rounds, token))
            return null;
        try
        {
            body.ValidateTopology(requireMatchingTrimParameters: true);
            var source = BrepConverter.ToKernel(body);
            var tolerance = Math.Min(5e-7, source.Tolerance / 20);
            var proved = rounds.Length == 4
                ? source.TryProveIndependentPostFootFit(rounds, BrepBlendRunOutKind.Round, tolerance, token, out var retry, out var fit)
                : source.TryProvePostFootRimFit(rounds[0], rounds[1], tolerance, token, out retry, out fit);
            if (!proved || retry is null || !TryValidatePostFootRoundRecord(retry, token, out _))
                return null;
            var at = fit.EdgeMidpoint;
            return new(fit.Edge, new(at.X, at.Y, at.Z), fit.FitSize);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool IsPostFootSeparateEndSelection(BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var first, var second] || first.Radius != second.Radius ||
            body.Edges[first.Edge.Index] is not { StartVertex: int a, EndVertex: int b } ||
            body.Edges[second.Edge.Index] is not { StartVertex: int c, EndVertex: int d } || a == b || c == d)
            return false;
        var sharesStart = a == c || a == d;
        var sharesEnd = b == c || b == d;
        if (sharesStart == sharesEnd)
            return false;

        var corner = sharesStart ? a : b;
        var incident = 0;
        foreach (var edge in body.Edges)
        {
            token.ThrowIfCancellationRequested();
            if (edge is null)
                return false;
            if ((edge.StartVertex == corner || edge.EndVertex == corner) && ++incident > 6)
                return false;
        }
        return incident == 6;
    }

    private static bool TryValidatePostFootRoundRecord(Brep rounded, CancellationToken token,
        [NotNullWhen(true)] out BrepRecord? record)
    {
        record = null;
        token.ThrowIfCancellationRequested();
        var candidate = BrepConverter.ToRecordWithRadialUses(rounded);
        BrepConverter.ValidateRecord(candidate);
        candidate.ValidateTopology(requireMatchingTrimParameters: true);
        var readback = BrepConverter.ToKernel(candidate);
        if (!readback.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !readback.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        token.ThrowIfCancellationRequested();
        record = candidate;
        return true;
    }
}
