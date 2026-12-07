// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the vertex normal lists, shared PolyVertAuxData, and normal transport in query/poly.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>Geometry attached to one or more directed polygon corners.</summary>
/// <param name="Normal">The finite oriented normal, or zero when absent.</param>
/// <param name="Parameters">Optional finite surface parameters.</param>
/// <param name="IndexValue">An optional caller-supplied index associated with this record.</param>
public readonly record struct PolygonBrepCornerData(Vector3d Normal, Point2d? Parameters = null, ulong? IndexValue = null);

public sealed partial class PolygonBrep
{
    private sealed record CornerGeometry(ImmutableArray<PolygonBrepCornerData> Data, ImmutableArray<int?> EdgeUseIndices,
        ImmutableDictionary<int, ImmutableArray<Vector3d>> VertexNormals);

    private static readonly CornerGeometry EmptyCornerGeometry = new([], [], ImmutableDictionary<int, ImmutableArray<Vector3d>>.Empty);
    private readonly CornerGeometry _cornerGeometry = EmptyCornerGeometry;

    /// <summary>Gets the shared corner geometry records in their supplied order.</summary>
    public ImmutableArray<PolygonBrepCornerData> CornerData => _cornerGeometry.Data;

    /// <summary>Gets the corner geometry index for each edge use, or an empty array when no links were supplied.</summary>
    /// <remarks>A null index denotes an edge use without corner geometry. Each link refers to the use's start vertex.</remarks>
    public ImmutableArray<int?> EdgeUseCornerDataIndices => _cornerGeometry.EdgeUseIndices;

    /// <summary>Creates a snapshot with a replacement geometry table and its directed corner links.</summary>
    /// <param name="data">Finite corner records. More than one edge use can reference the same entry.</param>
    /// <param name="edgeUseIndices">One optional record index per directed edge use, or an empty array to clear the links.</param>
    /// <exception cref="ArgumentException">An array is uninitialized or contains invalid records, links, or counts.</exception>
    public PolygonBrep WithCornerData(ImmutableArray<PolygonBrepCornerData> data, ImmutableArray<int?> edgeUseIndices)
    {
        if (data.IsDefault || data.Any(static item => !item.Normal.IsFinite ||
                item.Parameters is { } uv && !(double.IsFinite(uv.X) && double.IsFinite(uv.Y))))
            throw new ArgumentException("Corner geometry must use finite coordinates.", nameof(data));
        if (edgeUseIndices.IsDefault || !edgeUseIndices.IsEmpty && edgeUseIndices.Length != EdgeUses.Length ||
            edgeUseIndices.Any(index => index is { } value && (uint)value >= (uint)data.Length))
            throw new ArgumentException("Supply one valid optional record index per edge use.", nameof(edgeUseIndices));
        return new(this, Vertices, Faces, VertexTolerances, _composites,
            cornerGeometry: _cornerGeometry with { Data = data, EdgeUseIndices = edgeUseIndices });
    }

    /// <summary>Gets the number of directed corner links to the specified shared record.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The corner data index is invalid.</exception>
    public int GetCornerDataUseCount(int index)
    {
        RequireIndex(index, CornerData.Length, nameof(index));
        return EdgeUseCornerDataIndices.Count(link => link == index);
    }

    /// <summary>Gets the stored list of normals at the specified vertex, in insertion order.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The vertex index is invalid.</exception>
    public ImmutableArray<Vector3d> GetVertexNormals(int vertex)
    {
        RequireIndex(vertex, Vertices.Length, nameof(vertex));
        return _cornerGeometry.VertexNormals.TryGetValue(vertex, out var normals) ? normals : [];
    }

    /// <summary>Creates a snapshot with a replacement list of normals at one vertex.</summary>
    /// <param name="vertex">The vertex index.</param>
    /// <param name="normals">The finite ordered normals. An empty array clears the list.</param>
    /// <exception cref="ArgumentOutOfRangeException">The vertex index is invalid.</exception>
    /// <exception cref="ArgumentException">The array is uninitialized or contains a nonfinite direction.</exception>
    public PolygonBrep WithVertexNormals(int vertex, ImmutableArray<Vector3d> normals)
    {
        RequireIndex(vertex, Vertices.Length, nameof(vertex));
        if (normals.IsDefault || normals.Any(static normal => !normal.IsFinite))
            throw new ArgumentException("Vertex normals must be finite.", nameof(normals));
        var existing = _cornerGeometry.VertexNormals;
        var updated = normals.IsEmpty ? existing.Remove(vertex) : existing.SetItem(vertex, normals);
        return ReferenceEquals(updated, existing) ? this : new(this, Vertices, Faces, VertexTolerances, _composites,
            cornerGeometry: _cornerGeometry with { VertexNormals = updated });
    }

    private CornerGeometry TransformCornerGeometry(ScaledVector3d x, ScaledVector3d y, ScaledVector3d z)
    {
        var geometry = _cornerGeometry;
        if (geometry.VertexNormals.IsEmpty && geometry.EdgeUseIndices.IsEmpty)
            return geometry;

        // The cofactors map oriented area directions, including under reflections and rank-two maps.
        var normalX = y.Cross(z);
        var normalY = z.Cross(x);
        var normalZ = x.Cross(y);
        var vertices = geometry.VertexNormals.ToBuilder();
        foreach (var (vertex, normals) in geometry.VertexNormals)
            vertices[vertex] = normals.Select(TransformNormal).ToImmutableArray();

        var data = geometry.Data.ToBuilder();
        var transformed = new HashSet<int>();
        foreach (var index in geometry.EdgeUseIndices)
            if (index is { } corner && transformed.Add(corner))
                data[corner] = data[corner] with { Normal = TransformNormal(data[corner].Normal) };
        return geometry with { Data = data.ToImmutable(), VertexNormals = vertices.ToImmutable() };

        Vector3d TransformNormal(Vector3d value)
        {
            var mapped = normalX.Scale(ScaledNumber.From(value.X)).Add(normalY.Scale(ScaledNumber.From(value.Y)))
                .Add(normalZ.Scale(ScaledNumber.From(value.Z)));
            return mapped.IsZero ? default : mapped.Unit(mapped.Length);
        }
    }
}
