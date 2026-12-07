// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts find_first_vertex_within_tol_to_pnt in geom/tools.rs.

namespace TedToolkit.Geometry;

/// <summary>The vertex accepted by a proximity search and the shortest distance it measured.</summary>
/// <param name="Match">The qualifying vertex, or null if no examined vertex qualified.</param>
/// <param name="NearestExaminedDistance">The smallest distance in model units among visited vertices.
/// An empty search or an unrepresentable distance yields positive infinity.</param>
public readonly record struct BrepVertexProximity(BrepVertexId? Match, double NearestExaminedDistance);

public sealed partial class Brep
{
    /// <summary>Finds the nearest qualifying vertex in an ordered candidate set.</summary>
    /// <param name="target">The finite point to compare in model space.</param>
    /// <param name="candidates">The vertices to consider, in caller-specified order.</param>
    /// <param name="tolerance">The finite nonnegative tolerance added to each vertex's own tolerance.</param>
    /// <returns>The first effectively coincident vertex (distance less than 1e-12 model units), or the nearest
    /// vertex strictly inside its combined tolerance. Exact distance ties keep the first candidate.</returns>
    /// <remarks>The shortest examined distance may belong to a vertex with a smaller tolerance than the selected vertex.</remarks>
    /// <exception cref="ArgumentException">The target is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or an examined vertex ID is invalid.</exception>
    public BrepVertexProximity FindNearbyVertex(Point3d target, ReadOnlySpan<BrepVertexId> candidates, double tolerance)
    {
        if (!target.IsFinite)
            throw new ArgumentException("The target point must be finite.", nameof(target));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        BrepVertexId? match = null;
        var nearest = double.PositiveInfinity;
        var nearestQualifying = double.PositiveInfinity;
        foreach (var id in candidates)
        {
            if ((uint)id.Index >= (uint)_vertices.Length)
                throw new ArgumentOutOfRangeException(nameof(candidates), "The vertex ID is outside the snapshot.");
            var vertex = GetVertex(id);
            var distance = vertex.Point.OffsetFrom(target).Length;
            if (distance < 1e-12)
                return new(id, distance);
            nearest = Math.Min(nearest, distance);
            if (distance < tolerance + vertex.Tolerance && distance < nearestQualifying)
            {
                match = id;
                nearestQualifying = distance;
            }
        }

        return new(match, nearest);
    }
}
