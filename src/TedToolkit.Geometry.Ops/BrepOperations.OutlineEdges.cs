// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the portable outline query in solidcore-ops/src/query.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The planar record pieces and source interval of a projected edge outline.</summary>
/// <param name="Source">The source edge interval in the portable body's edge order.</param>
/// <param name="Pieces">The planar record pieces.</param>
public sealed record ProjectedOutlineEdgeRecord(BrepOutlineStretch Source, ImmutableArray<PlanarCurvePieceRecord> Pieces);

public static partial class BrepOperations
{
    /// <summary>Reads directional outline intervals from a portable body.</summary>
    /// <param name="body">The portable B-rep whose indices identify the edges.</param>
    /// <param name="viewDirection">The unit direction toward the observer.</param>
    /// <param name="modelSize">The positive finite model size.</param>
    /// <param name="cancellationToken">Cancels conversion and classification.</param>
    /// <returns>The outline intervals in edge and parameter order.</returns>
    /// <inheritdoc cref="Brep.GetOutlineStretches" path="/exception"/>
    public static ImmutableArray<BrepOutlineStretch> GetOutlineStretches(BrepRecord body, Vector3d viewDirection, double modelSize,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToKernel(body).GetOutlineStretches(viewDirection, modelSize, cancellationToken);
    }

    /// <summary>Projects the directional edge outline of a portable body onto a frame's XY plane.</summary>
    /// <param name="body">The portable B-rep.</param>
    /// <param name="frame">The portable projection plane whose Z axis points toward the observer.</param>
    /// <param name="modelSize">The positive finite model size.</param>
    /// <param name="cancellationToken">Cancels conversion and projection.</param>
    /// <returns>The planar pieces grouped by original edge interval.</returns>
    /// <inheritdoc cref="Brep.ProjectOutlineEdges" path="/exception"/>
    public static ImmutableArray<ProjectedOutlineEdgeRecord> ProjectOutlineEdges(BrepRecord body, FrameRecord frame, double modelSize,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return [.. BrepConverter.ToKernel(body).ProjectOutlineEdges(FrameConverter.ToKernel(frame), modelSize, cancellationToken)
            .Select(group => new ProjectedOutlineEdgeRecord(group.Source, [.. group.Pieces.Select(PlanarProfileConverter.ToRecord)]))];
    }
}
