// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundConvexBoreLedgePairSelection(BrepRecord body,
        Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var first, var second] || first.Radius != second.Radius || body.Faces.IsDefaultOrEmpty ||
            !body.Faces.Any(face => face.SurfaceLabel is CylinderSurfaceRecord) ||
            body.Edges[first.Edge.Index] is not { Curve: SegmentRecord or SplineCurveRecord { Degree: 1 },
                StartVertex: int a, EndVertex: int b } ||
            body.Edges[second.Edge.Index] is not { Curve: SegmentRecord or SplineCurveRecord { Degree: 1 },
                StartVertex: int c, EndVertex: int d } || a == b || c == d ||
            (a == c || a == d) == (b == c || b == d))
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            if (!ExactRoundBuilder.TryRoundConvexBoreLedgePair(source, first, second, token, out var rounded, out var faces))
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
