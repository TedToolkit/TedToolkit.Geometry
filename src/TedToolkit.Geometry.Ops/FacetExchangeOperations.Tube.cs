// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sampled tube construction in SolidCore's faceted_exchange/mesh.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Creates a capped polygonal tube along a polyline, optionally with an open bore and annular ends.</summary>
    /// <param name="path">The finite path points in source coordinates. Consecutive points within 1e-9 source units are consolidated.</param>
    /// <param name="outerRadius">The finite positive outer radius in source units.</param>
    /// <param name="sides">The number of corners in each polygonal section, at least three.</param>
    /// <param name="tube">The oriented mesh with transported section rings on success.</param>
    /// <param name="innerRadius">The bore radius, strictly between zero and the outer radius, or null for a solid bar.</param>
    /// <returns>True when the path retains at least two points and the sampling request produces a representable mesh.</returns>
    /// <remarks>Section rings meet at mitres except at sharp bends, where sliding is limited. The construction retains the
    /// geometric effect of the supplied path. It performs no self-intersection test.</remarks>
    public static bool TryCreateTube(ReadOnlySpan<Coordinate3> path, double outerRadius, int sides,
        [NotNullWhen(true)] out FacetMeshRecord? tube, double? innerRadius = null)
    {
        tube = null;
        if (!FacetSourceMesh.TryCreateTube(FacetFaceConverter.ToKernel(path), outerRadius, innerRadius, sides,
                out var points, out var triangles))
            return false;
        tube = new([.. points.Select(Write)], [.. triangles.Select(t => new FacetTriangleRecord(t.A, t.B, t.C))]);
        return true;
    }
}
