// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/difference.rs orientation and sliver cleanup. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Aligns neighboring triangle winding and turns closed inward components outward.</summary>
    /// <param name="mesh">The source triangles keyed by shared vertex indices.</param>
    /// <param name="oriented">The source mesh with the corrected triangle winding on success.</param>
    /// <returns>True when every position is finite and every triangle index is valid.</returns>
    /// <remarks>Only edges with two incident faces propagate orientation. The seed orientation of open sheets is retained.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool TryOrient(FacetMeshRecord mesh, [NotNullWhen(true)] out FacetMeshRecord? oriented)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        oriented = null;
        if (!FacetSourceMesh.TryOrient(FacetFaceConverter.ToKernel(mesh.Positions.AsSpan()),
                FacetFaceConverter.ToKernel(mesh.Triangles.AsSpan()), out var triangles))
            return false;
        oriented = mesh with { Triangles = WriteTriangles(triangles) };
        return true;
    }

    /// <summary>Removes triangles whose doubled area is at or below the supplied threshold.</summary>
    /// <param name="mesh">The source triangle mesh.</param>
    /// <param name="minimumDoubledArea">The nonnegative finite threshold in square source units.</param>
    /// <param name="cleaned">The surviving triangles in source order over the original positions.</param>
    /// <returns>True when the threshold and all triangle indices are valid.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool TryRemoveSlivers(FacetMeshRecord mesh, double minimumDoubledArea,
        [NotNullWhen(true)] out FacetMeshRecord? cleaned)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        cleaned = null;
        if (!FacetSourceMesh.TryRemoveSlivers(FacetFaceConverter.ToKernel(mesh.Positions.AsSpan()),
                FacetFaceConverter.ToKernel(mesh.Triangles.AsSpan()), minimumDoubledArea, out var triangles))
            return false;
        cleaned = mesh with { Triangles = WriteTriangles(triangles) };
        return true;
    }
}
