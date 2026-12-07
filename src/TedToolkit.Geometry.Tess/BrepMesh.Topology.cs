// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometric queries in SolidCore's solidcore-tess/src/mesh.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public sealed partial record BrepMesh
{
    /// <summary>Gets the distinct source face indices incident to each B-rep edge, in radial order.</summary>
    /// <remarks>The outer array is in <see cref="EdgeVertices"/> order. A wire edge has an empty entry.
    /// A mesh constructed without incidence data has an empty outer array.</remarks>
    public ImmutableArray<ImmutableArray<int>> EdgeFaces { get; init; } = [];

    /// <summary>Gets the source edge indices incident to a face, in increasing edge-index order.</summary>
    /// <param name="face">The zero-based source face index.</param>
    /// <returns>The incident edges, or an empty array when the face has no occurrences in the mesh incidence data.</returns>
    public ImmutableArray<int> GetFaceEdges(int face)
    {
        if (face < 0 || EdgeFaces.IsDefaultOrEmpty)
            return [];
        var edges = ImmutableArray.CreateBuilder<int>();
        for (var i = 0; i < EdgeFaces.Length; i++)
            if (!EdgeFaces[i].IsDefaultOrEmpty && EdgeFaces[i].Contains(face))
                edges.Add(i);
        return edges.ToImmutable();
    }

    /// <summary>Counts the distinct face labels carried by the mesh's triangles.</summary>
    /// <returns>The number of distinct labels, or zero for an empty or default triangle buffer.</returns>
    /// <remarks>The count includes negative labels and labels on triangles with invalid corner indices.</remarks>
    public int CountFacesWithTriangles()
    {
        if (Triangles.IsDefaultOrEmpty)
            return 0;

        var faces = new HashSet<int>();
        foreach (var triangle in Triangles.AsSpan())
            faces.Add(triangle.Face);
        return faces.Count;
    }

    /// <summary>Identifies source faces with at least one triangle whose indices resolve in the mesh.</summary>
    /// <param name="faceCount">The number of faces in the source B-rep.</param>
    /// <returns>A flag for each face in source order. Triangle records outside that range are ignored.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face count is negative.</exception>
    public ImmutableArray<bool> GetFacesWithTriangles(int faceCount)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(faceCount);
        var faces = ImmutableArray.CreateBuilder<bool>(faceCount);
        faces.Count = faceCount;
        foreach (var triangle in Triangles.AsSpan())
        {
            var face = triangle.Face;
            if ((uint)face < (uint)faceCount && !faces[face] && TryGetTriangleVertices(triangle, out _))
                faces[face] = true;
        }
        return faces.MoveToImmutable();
    }

    /// <summary>Resolves a triangle's vertex positions in the triangle's stored order.</summary>
    /// <param name="triangle">The vertex indices to resolve.</param>
    /// <param name="vertices">The three vertices on success, or the default tuple.</param>
    /// <returns>True when all three indices are valid in this mesh.</returns>
    public bool TryGetTriangleVertices(MeshTriangle triangle, out (Coordinate3 A, Coordinate3 B, Coordinate3 C) vertices)
    {
        vertices = default;
        if (Vertices.IsDefaultOrEmpty || (uint)triangle.A >= (uint)Vertices.Length ||
            (uint)triangle.B >= (uint)Vertices.Length || (uint)triangle.C >= (uint)Vertices.Length)
            return false;
        vertices = (Vertices[triangle.A], Vertices[triangle.B], Vertices[triangle.C]);
        return true;
    }
}
