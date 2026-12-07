// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts topology/brep/p5.rs::squeeze_face.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The topology after squeezing a face and the identities edited by the squeeze.</summary>
/// <param name="Body">The resulting snapshot.</param>
/// <param name="DeletedVertices">Deleted vertex IDs in the source snapshot.</param>
/// <param name="DeletedEdges">Deleted edge IDs in the source snapshot.</param>
/// <param name="NewEdges">Surviving edges split from the former boundary, identified in the result.</param>
public sealed record BrepFaceSqueezeResult(Brep Body, ImmutableArray<BrepVertexId> DeletedVertices,
    ImmutableArray<BrepEdgeId> DeletedEdges, ImmutableArray<BrepEdgeId> NewEdges);

public sealed partial class Brep
{
    /// <summary>Deletes a face, then squeezes and stitches its former boundary.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="stitchTolerance">The nonnegative finite model distance for the local stitch. The default is twice the body tolerance.</param>
    /// <param name="cancellationToken">Cancels the removal and stitch.</param>
    /// <returns>The edited snapshot and the identities deleted or added by the stitch.</returns>
    /// <remarks>Exposed boundaries become wires. Call <see cref="IsFaceBoundaryDegenerate"/> first when deleting only
    /// degenerate faces. Other parts of the body are outside the stitch.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or stitch tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The face belongs to no shell.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepFaceSqueezeResult SqueezeFace(BrepFaceId face, double? stitchTolerance = null,
        CancellationToken cancellationToken = default) =>
        SqueezeFaceCore(face, stitchTolerance, out _, out _, cancellationToken);

    private BrepFaceSqueezeResult SqueezeFaceCore(BrepFaceId face, double? stitchTolerance,
        out BrepVertexId[] boundaryVertices, out BrepEdgeId[] boundaryEdges, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        var tolerance = stitchTolerance ?? 2 * Tolerance;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(stitchTolerance));
        var (vertices, edges) = GetFaceBoundary(entity);
        var open = RemoveFacesCore([face], retainBoundary: true, out var edgeMap, out var vertexMap, out _, cancellationToken);
        var stitch = BrepStitcher.SqueezeReleasedBoundary(open, vertices.Select(id => vertexMap[id]).ToHashSet(),
            edges.Select(id => edgeMap[id]).ToHashSet(), tolerance, cancellationToken);
        (boundaryVertices, boundaryEdges) = (stitch.BoundaryVertices, stitch.BoundaryEdges);
        var deletedVertices = stitch.DeletedVertices.ToHashSet();
        var deletedEdges = stitch.DeletedEdges.ToHashSet();
        return new(stitch.Body,
            [.. vertexMap.Where(pair => deletedVertices.Contains(pair.Value)).Select(pair => pair.Key).OrderBy(id => id.Index)],
            [.. edgeMap.Where(pair => deletedEdges.Contains(pair.Value)).Select(pair => pair.Key).OrderBy(id => id.Index)],
            [.. stitch.NewEdges]);
    }
}
