// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the polygon branch of topology/brep_cache.rs to immutable snapshots.

namespace TedToolkit.Geometry.Tess;

/// <summary>A reusable spatial index of vertices, edges, and faces of one polygonal B-rep.</summary>
/// <remarks>Queries return tolerance-padded bounds candidates in topology order.</remarks>
public sealed class PolygonBrepSpatialIndex
{
    private readonly TopologyBoundsIndex _index;

    internal PolygonBrepSpatialIndex(PolygonBrep body, TopologyBoundsIndex index) => (Body, _index) = (body, index);

    /// <summary>Gets the polygonal snapshot whose indices this index returns.</summary>
    public PolygonBrep Body { get; }

    /// <summary>Finds vertex indices whose bounds touch the query box.</summary>
    public int[] FindVertices(Bounds3d bounds) => _index.FindVertices(bounds);

    /// <summary>Finds edge indices whose bounds touch the query box.</summary>
    public int[] FindEdges(Bounds3d bounds) => _index.FindEdges(bounds);

    /// <summary>Finds face indices whose bounds touch the query box.</summary>
    public int[] FindFaces(Bounds3d bounds) => _index.FindFaces(bounds);
}

public sealed partial class PolygonBrep
{
    /// <summary>Builds a spatial index for repeated box queries on this snapshot.</summary>
    /// <param name="cancellationToken">Cancels bounds collection and tree construction.</param>
    /// <returns>An index tied to this snapshot.</returns>
    /// <exception cref="ArithmeticException">An entity box or the tree extent cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public PolygonBrepSpatialIndex CreateSpatialIndex(CancellationToken cancellationToken = default) => new(this,
        new(Vertices.Length, Edges.Length, Faces.Length, GetVertexBounds, ReadIndexedEdgeBounds, ReadIndexedFaceBounds,
            0, polygon: true, cancellationToken));

    private Bounds3d ReadIndexedEdgeBounds(int edge)
    {
        var tolerance = 0d;
        foreach (var use in _edgeRings[edge])
            tolerance = Math.Max(tolerance, EdgeUseTolerances[use]);
        return GetEdgeBounds(edge).Expand(tolerance);
    }

    private Bounds3d ReadIndexedFaceBounds(int face) => GetFaceBounds(face).Expand(Faces[face].Tolerance);
}
