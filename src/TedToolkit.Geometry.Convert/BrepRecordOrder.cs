// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-convert/src/brep.rs::{Order,Piece} and solidcore-ops/src/order.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>One portable copy of a kernel edge shared by several boundary pieces.</summary>
/// <param name="KernelEdge">The edge of the exported snapshot.</param>
/// <param name="RecordEdge">The index of the copy in the portable record.</param>
/// <param name="RecordFaces">The distinct incident face indices in ascending order.</param>
public readonly record struct BrepRecordEdgePiece(BrepEdgeId KernelEdge, int RecordEdge, ImmutableArray<int> RecordFaces);

/// <summary>Maps records to the entities of the snapshot used in a conversion.</summary>
public sealed class BrepRecordOrder
{
    internal BrepRecordOrder(BrepRecord record, ImmutableArray<BrepFaceId> faces, ImmutableArray<BrepEdgeId> edges,
        ImmutableArray<BrepVertexId> vertices)
    {
        _record = record;
        Faces = faces;
        Edges = edges;
        Vertices = vertices;
    }

    private readonly BrepRecord _record;

    /// <summary>Gets the kernel face at each record face index.</summary>
    public ImmutableArray<BrepFaceId> Faces { get; }

    /// <summary>Gets the kernel edge at each record edge index. Several copies can name one edge.</summary>
    public ImmutableArray<BrepEdgeId> Edges { get; }

    /// <summary>Gets the kernel vertex at each record vertex index. Several copies can name one vertex.</summary>
    public ImmutableArray<BrepVertexId> Vertices { get; }

    /// <summary>Gets the kernel face named by a portable index.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside the face table.</exception>
    public BrepFaceId GetFace(int recordIndex) => Get(Faces, recordIndex);

    /// <summary>Gets the kernel edge named by a portable index.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside the edge table.</exception>
    public BrepEdgeId GetEdge(int recordIndex) => Get(Edges, recordIndex);

    /// <summary>Gets the kernel vertex named by a portable index.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside the vertex table.</exception>
    public BrepVertexId GetVertex(int recordIndex) => Get(Vertices, recordIndex);

    /// <summary>Gets the first record index of each kernel face.</summary>
    public ImmutableDictionary<BrepFaceId, int> GetRecordFaces() => Invert(Faces);

    /// <summary>Gets the first record index of each kernel edge.</summary>
    public ImmutableDictionary<BrepEdgeId, int> GetRecordEdges() => Invert(Edges);

    /// <summary>Gets the first record index of each kernel vertex.</summary>
    public ImmutableDictionary<BrepVertexId, int> GetRecordVertices() => Invert(Vertices);

    /// <summary>Gets every copy of each duplicated kernel edge in record order.</summary>
    public ImmutableArray<BrepRecordEdgePiece> GetEdgePieces()
    {
        var seen = new HashSet<BrepEdgeId>();
        var duplicated = new HashSet<BrepEdgeId>();
        foreach (var edge in Edges)
            if (!seen.Add(edge))
                duplicated.Add(edge);
        if (duplicated.Count == 0)
            return [];
        var pieces = ImmutableArray.CreateBuilder<BrepRecordEdgePiece>();
        for (var i = 0; i < Edges.Length; i++)
            if (duplicated.Contains(Edges[i]))
            {
                var uses = _record.Edges[i].Uses.GetValueOrDefault();
                pieces.Add(new(Edges[i], i, uses.IsDefaultOrEmpty ? [] : [.. uses.Select(use => use.Face).Distinct().Order()]));
            }
        return pieces.ToImmutable();
    }

    private static T Get<T>(ImmutableArray<T> ids, int recordIndex) => (uint)recordIndex < (uint)ids.Length
        ? ids[recordIndex] : throw new ArgumentOutOfRangeException(nameof(recordIndex));

    private static ImmutableDictionary<T, int> Invert<T>(ImmutableArray<T> ids) where T : notnull
    {
        var result = ImmutableDictionary.CreateBuilder<T, int>();
        for (var i = 0; i < ids.Length; i++)
            result.TryAdd(ids[i], i);
        return result.ToImmutable();
    }
}
