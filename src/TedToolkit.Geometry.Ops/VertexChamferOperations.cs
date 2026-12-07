// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/vertex_chamfer.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Plans vertex chamfers from portable, prepared corners.</summary>
public static class VertexChamferOperations
{
    /// <summary>Returns each corner's cutting tool, or the first refusal in the request.</summary>
    public static bool TryPlan(ReadOnlySpan<VertexChamferCornerRecord> corners, double pickReach, out ImmutableArray<VertexChamferCutRecord> cuts,
        out VertexChamferRefusalRecord refusal)
    {
        cuts = [];
        refusal = default;
        var prepared = new VertexChamferCorner[corners.Length];
        for (var i = 0; i < corners.Length; i++)
            prepared[i] = VertexChamferConverter.ToKernel(corners[i]);
        if (!VertexChamfer.TryPlan(prepared, pickReach, out var result, out var diagnostic))
        {
            refusal = VertexChamferConverter.ToRecord(diagnostic);
            return false;
        }
        cuts = [.. result.Select(VertexChamferConverter.ToRecord)];
        return true;
    }
}
