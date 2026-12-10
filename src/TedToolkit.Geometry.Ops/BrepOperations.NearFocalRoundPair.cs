// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the selected near-focal continuation in solidcore-ops/tests/blend_overflow_first.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundNearFocalPairSelection(BrepRecord body,
        Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds is not [var first, var second] || first.Radius != second.Radius || body.Faces.IsDefaultOrEmpty ||
            body.Edges[first.Edge.Index] is not { StartVertex: int start, EndVertex: int end } ||
            body.Edges[second.Edge.Index] is not { StartVertex: int otherStart, EndVertex: int otherEnd } ||
            start == end || otherStart == otherEnd || (end != otherStart && otherEnd != start) ||
            !body.Faces.Any(face => face.SurfaceLabel is SphereSurfaceRecord) ||
            !body.Faces.Any(face => face.SurfaceLabel is CylinderSurfaceRecord cylinder &&
                cylinder.Radius > first.Radius && cylinder.Radius - first.Radius < cylinder.Radius / 16))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            var budget = Math.Min(8e-7, source.Tolerance);
            if (!source.TryAssembleNearFocalRoundPair(rounds, budget, cancellationToken, out var result, out var added))
                return null;

            var record = BrepConverter.ToRecordWithRadialUses(result);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var read = BrepConverter.ToKernel(record, validateTopology: true);
            if (!read.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !read.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            // Kernel returns the appended round and End IDs in result face order.
            return (record, [.. added]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
