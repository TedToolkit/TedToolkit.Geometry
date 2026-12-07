// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the open-edge repair stage in SolidCore's faceted_exchange/mend.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Repairs open mesh edges, including T-junctions and gaps the size of a single triangle.</summary>
    /// <param name="mesh">An indexed facet mesh in source units.</param>
    /// <param name="repaired">The repaired mesh on success. The original positions and their identifiers are retained.</param>
    /// <returns>True when the input positions are finite and referenced indices exist.</returns>
    /// <remarks>Only corners on open edges are welded. A successful repair may still leave open boundaries.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    public static bool TryRepairOpenEdges(FacetMeshRecord mesh, [NotNullWhen(true)] out FacetMeshRecord? repaired)
    {
        var source = ReadShell(mesh);
        repaired = null;
        if (source.Points.Any(point => !point.IsFinite) ||
            source.Triangles.Any(t => t.A >= source.Points.Length || t.B >= source.Points.Length || t.C >= source.Points.Length))
            return false;
        var faces = source.Triangles.ToList();
        var part = Enumerable.Repeat(0u, faces.Count).ToList();
        FacetMeshRepair.RepairEdges(source.Points, faces, part);
        repaired = mesh with { Triangles = WriteTriangles(faces.ToArray()) };
        return true;
    }
}
