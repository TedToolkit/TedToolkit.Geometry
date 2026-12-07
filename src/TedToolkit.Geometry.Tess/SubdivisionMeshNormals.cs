// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts vertex_normals in SolidCore's geom/form_subdivision.rs.

namespace TedToolkit.Geometry.Tess;

/// <summary>Evaluates area-weighted normals on indexed subdivision mesh data.</summary>
public static class SubdivisionMeshNormals
{
    /// <summary>Accumulates oriented triangle normals at their vertices in triangle order.</summary>
    /// <param name="points">The finite mesh positions.</param>
    /// <param name="triangles">The zero-based position indices of oriented triangles.</param>
    /// <param name="normals">The normalized sums. Vertices without a usable sum use positive Z.</param>
    /// <returns>True when the geometry and indices fit the subdivision evaluation budget.</returns>
    public static bool TryCompute(ReadOnlySpan<Point3d> points, ReadOnlySpan<(int A, int B, int C)> triangles, out Vector3d[] normals)
    {
        normals = [];
        if (points.Length > CatmullClarkSubdivision3d.MaximumStepControls || triangles.Length > 2 * CatmullClarkSubdivision3d.MaximumStepFaces)
            return false;
        foreach (var point in points)
            if (!point.IsFinite)
                return false;
        var sums = new Vector3d[points.Length];
        foreach (var (a, b, c) in triangles)
        {
            if ((uint)a >= (uint)points.Length || (uint)b >= (uint)points.Length || (uint)c >= (uint)points.Length)
                return false;
            var normal = points[b].OffsetFrom(points[a]).Cross(points[c].OffsetFrom(points[a]));
            sums[a] = sums[a].Add(normal);
            sums[b] = sums[b].Add(normal);
            sums[c] = sums[c].Add(normal);
        }
        for (var i = 0; i < sums.Length; i++)
            sums[i] = CatmullClarkSubdivision3d.TryNormalizeSubdivisionNormal(sums[i], out var normal) ? normal : new(0, 0, 1);
        normals = sums;
        return true;
    }
}
