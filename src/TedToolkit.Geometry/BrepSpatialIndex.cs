// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep_cache.rs to immutable snapshots.

namespace TedToolkit.Geometry;

/// <summary>A reusable spatial index of the vertices, trimmed edges, and faces of one B-rep snapshot.</summary>
/// <remarks>Queries return bounds candidates in topology order. A result's bounds can intersect a query
/// even when its underlying geometry does not.</remarks>
public sealed class BrepSpatialIndex
{
    private readonly TopologyBoundsIndex _index;

    internal BrepSpatialIndex(Brep body, CancellationToken cancellationToken)
    {
        Body = body;
        _index = new(body.Vertices.Length, body.Edges.Length, body.Faces.Length,
            i => new Bounds3d(body.GetVertex(new(i)).Point).Expand(body.GetVertex(new(i)).Tolerance),
            i => body.GetEdgeBounds(new(i)).Expand(body.GetEdge(new(i)).Tolerance),
            i => body.GetFaceBounds(new(i), modelTolerance: body.GetFace(new(i)).Tolerance),
            body.Tolerance, polygon: false, cancellationToken);
    }

    /// <summary>Gets the immutable snapshot whose IDs this index returns.</summary>
    public Brep Body { get; }

    /// <summary>Finds vertices whose tolerance bounds touch the query box.</summary>
    public BrepVertexId[] FindVertices(Bounds3d bounds) => Array.ConvertAll(_index.FindVertices(bounds), index => new BrepVertexId(index));

    /// <summary>Finds edges whose tolerance-padded bounds touch the query box.</summary>
    public BrepEdgeId[] FindEdges(Bounds3d bounds) => Array.ConvertAll(_index.FindEdges(bounds), index => new BrepEdgeId(index));

    /// <summary>Finds faces whose conservative tolerance-padded bounds touch the query box.</summary>
    public BrepFaceId[] FindFaces(Bounds3d bounds) => Array.ConvertAll(_index.FindFaces(bounds), index => new BrepFaceId(index));
}

public sealed partial class Brep
{
    /// <summary>Builds a spatial index for repeated box queries on this snapshot.</summary>
    /// <param name="cancellationToken">Cancels bounds collection and tree construction.</param>
    /// <returns>An index tied to this snapshot. Build a new index for a modified snapshot.</returns>
    /// <exception cref="ArithmeticException">An entity box or the tree extent cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSpatialIndex CreateSpatialIndex(CancellationToken cancellationToken = default) => new(this, cancellationToken);
}

internal sealed class TopologyBoundsIndex
{
    private readonly SpatialTree<Entity>? _vertices;
    private readonly SpatialTree<Entity>? _edges;
    private readonly SpatialTree<Entity>? _faces;

    internal TopologyBoundsIndex(int vertexCount, int edgeCount, int faceCount, Func<int, Bounds3d> vertexBounds,
        Func<int, Bounds3d> edgeBounds, Func<int, Bounds3d> faceBounds, double tolerance, bool polygon,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var root = Bounds3d.Empty;
        var vertices = ReadBounds(vertexCount, vertexBounds);
        var edges = ReadBounds(edgeCount, edgeBounds);
        var faces = ReadBounds(faceCount, faceBounds);
        if (root.IsInitial)
            return;
        root = root.Expand(100 * tolerance);
        if (!polygon)
        {
            var size = root.Size;
            root = root.Include(root.Max.Along(size, 0.15)).Include(root.Min.Along(size, -0.15));
        }
        if (!IsFinite(root))
            throw new ArithmeticException("The spatial index root cannot be represented in double precision.");
        _vertices = Build(vertices, SpatialNodeGeometry.General);
        _edges = Build(edges, polygon ? SpatialNodeGeometry.LineSegment : SpatialNodeGeometry.General);
        _faces = Build(faces, polygon ? SpatialNodeGeometry.Polygon : SpatialNodeGeometry.General);

        Bounds3d[] ReadBounds(int count, Func<int, Bounds3d> read)
        {
            var bounds = new Bounds3d[count];
            for (var i = 0; i < bounds.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                bounds[i] = read(i);
                if (!IsFinite(bounds[i]))
                    throw new ArithmeticException("An entity extent cannot be represented in double precision.");
                root = root.Union(bounds[i]);
            }
            return bounds;
        }

        SpatialTree<Entity> Build(Bounds3d[] bounds, SpatialNodeGeometry geometry)
        {
            var tree = new SpatialTree<Entity>(root);
            for (var i = 0; i < bounds.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                tree.Add(bounds[i], new(i), geometry);
            }
            return tree;
        }
    }

    internal int[] FindVertices(Bounds3d bounds) => Find(_vertices, bounds);
    internal int[] FindEdges(Bounds3d bounds) => Find(_edges, bounds);
    internal int[] FindFaces(Bounds3d bounds) => Find(_faces, bounds);

    private static bool IsFinite(Bounds3d bounds) => bounds.IsValid && bounds.Min.IsFinite && bounds.Max.IsFinite;

    private static int[] Find(SpatialTree<Entity>? tree, Bounds3d bounds) =>
        tree is null ? [] : tree.Query(bounds).Select(entry => entry.Item!.Index).Order().ToArray();

    private sealed record Entity(int Index);
}
