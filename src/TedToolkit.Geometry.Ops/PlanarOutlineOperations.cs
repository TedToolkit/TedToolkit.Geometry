// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable outline queries in solidcore-ops/src/outline.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Normalizes and compares portable projected outline pieces.</summary>
public static class PlanarOutlineOperations
{
    /// <summary>Normalizes the pieces of a projected edge stretch, removing isolated points.</summary>
    public static ImmutableArray<PlanarCurvePieceRecord> TidyStretch(ReadOnlySpan<PlanarCurvePieceRecord> pieces) =>
        [.. PlanarOutline.TidyStretch(Read(pieces)).Select(PlanarProfileConverter.ToRecord)];

    /// <summary>Normalizes the conics and contiguous arcs of a projected silhouette.</summary>
    public static ImmutableArray<PlanarCurvePieceRecord> TidySilhouette(ReadOnlySpan<PlanarCurvePieceRecord> pieces) =>
        [.. PlanarOutline.TidySilhouette(Read(pieces)).Select(PlanarProfileConverter.ToRecord)];

    /// <summary>Tests an outline point against a portable projected curve using the given distance tolerance.</summary>
    public static bool IsNear(PlanarCurvePieceRecord piece, Coordinate2 point, double tolerance) =>
        PlanarOutline.IsNear(PlanarProfileConverter.ToKernel(piece), new(point.X, point.Y), tolerance);

    /// <summary>Moves each open endpoint to the first earlier endpoint within the given gap.</summary>
    public static ImmutableArray<PlanarCurvePieceRecord> SnapSharedEndpoints(ReadOnlySpan<PlanarCurvePieceRecord> pieces, double gap) =>
        [.. PlanarOutline.SnapSharedEndpoints(Read(pieces), gap).Select(PlanarProfileConverter.ToRecord)];

    /// <summary>Merges overlapping collinear intervals and removes duplicate nonline pieces.</summary>
    public static ImmutableArray<PlanarCurvePieceRecord> MergeCoincident(ReadOnlySpan<PlanarCurvePieceRecord> pieces, double tolerance) =>
        [.. PlanarOutline.MergeCoincident(Read(pieces), tolerance).Select(PlanarProfileConverter.ToRecord)];

    private static PlanarCurvePiece[] Read(ReadOnlySpan<PlanarCurvePieceRecord> pieces)
    {
        var result = new PlanarCurvePiece[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
            result[i] = PlanarProfileConverter.ToKernel(pieces[i]);
        return result;
    }
}
