// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundConvexBoreLedgeSelection(BrepRecord body,
        Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var selection] || body.Faces.IsDefault ||
            body.Edges[selection.Edge.Index].Curve is not (SegmentRecord or SplineCurveRecord { Degree: 1 }) ||
            !body.Faces.Any(face => face.SurfaceLabel is CylinderSurfaceRecord))
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            if (!ExactRoundBuilder.TryRoundConvexBoreLedge(source, selection, token, out var rounded, out var pass))
                return null;
            var portable = BrepConverter.ToRecordWithRadialUses(rounded);
            BrepConverter.ValidateRecord(portable);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            token.ThrowIfCancellationRequested();
            return (portable, [pass.Round]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
