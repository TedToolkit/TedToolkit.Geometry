// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Mesh::faceted in solidcore-tess/src/mesh.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public sealed partial record BrepMesh
{
    /// <summary>Exports the indexed surface as a source mesh for faceted exchange.</summary>
    /// <returns>The original positions and triangles in their stored order and winding.</returns>
    /// <remarks>Preserves coincident positions and raw corner indices, including nonnegative indices outside the position buffer.
    /// The result contains only positions and triangle corners.</remarks>
    /// <exception cref="OverflowException">A triangle has a negative vertex index.</exception>
    public FacetMeshRecord ToFacetMeshRecord()
    {
        var triangles = ImmutableArray.CreateBuilder<FacetTriangleRecord>(Triangles.IsDefault ? 0 : Triangles.Length);
        foreach (var triangle in Triangles.AsSpan())
            triangles.Add(new(checked((uint)triangle.A), checked((uint)triangle.B), checked((uint)triangle.C)));

        return new(Vertices.IsDefault ? [] : Vertices, triangles.MoveToImmutable());
    }
}
