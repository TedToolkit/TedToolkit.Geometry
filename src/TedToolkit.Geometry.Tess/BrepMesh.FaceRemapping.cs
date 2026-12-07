// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesh.rs::Mesh::remap_faces.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

public sealed partial record BrepMesh
{
    /// <summary>Filters and relabels triangles by their stored face labels.</summary>
    /// <param name="mapFace">A mapping called once per triangle in stored order, including repeated labels.
    /// Return <see langword="null"/> to omit that triangle.</param>
    /// <returns>A mesh retaining the selected triangles, their winding, and their corresponding corner normals.</returns>
    /// <remarks>Vertex and edge buffers are shared with this mesh. Edge incidence and diagnostics retain their
    /// original B-rep addresses. Exceptions from <paramref name="mapFace"/> propagate, and this mesh stays unchanged.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mapFace"/> is <see langword="null"/>.</exception>
    /// <exception cref="InvalidOperationException">A supplied corner-normal buffer lacks one triple per triangle.</exception>
    public BrepMesh RemapTriangleFaces(Func<int, int?> mapFace)
    {
        ArgumentNullException.ThrowIfNull(mapFace);

        var triangles = Triangles.AsSpan();
        var normals = CornerNormals.AsSpan();
        if (!normals.IsEmpty && normals.Length != triangles.Length)
            throw new InvalidOperationException("The mesh must supply a normal triple for each triangle.");
        if (triangles.IsEmpty)
            return this;

        var remappedTriangles = ImmutableArray.CreateBuilder<MeshTriangle>(triangles.Length);
        var remappedNormals = normals.IsEmpty ? null : ImmutableArray.CreateBuilder<MeshTriangleNormals>(triangles.Length);
        for (var index = 0; index < triangles.Length; index++)
        {
            var triangle = triangles[index];
            if (mapFace(triangle.Face) is not { } face)
                continue;

            remappedTriangles.Add(triangle with { Face = face });
            if (remappedNormals is not null)
                remappedNormals.Add(normals[index]);
        }

        return this with
        {
            Triangles = remappedTriangles.ToImmutable(),
            CornerNormals = remappedNormals?.ToImmutable() ?? CornerNormals,
        };
    }
}
