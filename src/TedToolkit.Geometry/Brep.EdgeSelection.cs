// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts find_edge in geom/tools.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Finds the closest point across the modeled intervals of all edges.</summary>
    /// <param name="point">The finite query position in model space.</param>
    /// <returns>The closest edge witness with its original curve parameter, or null when no edge yields a witness.</returns>
    /// <remarks>Exact distance ties keep the first edge in snapshot order. A witness at an endpoint
    /// retains the edge ID and evaluates on the in-domain side of the endpoint.</remarks>
    /// <exception cref="ArgumentException">The query point is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A required edge projection cannot be resolved at the available precision.</exception>
    public BrepClosestPoint? ClosestEdgeTo(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("A finite query point is required.", nameof(point));

        BrepClosestPoint? closest = null;
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = _edges[i];
            var tolerance = Math.Min(10 * edge.Tolerance, double.MaxValue);
            BrepClosestPoint? candidate;
            if (edge.Curve is CurveOnSurface)
            {
                // The source uses the curve-on-surface drop override for these edges.
                var drop = edge.Curve.DropPoint(point, new(CurvePointQuery.Closest, tolerance), edge.Interval);
                candidate = drop.Solution is { } hit
                    ? new(hit.Point, hit.Distance, edge: id, edgeParameter: hit.Parameters.Min, edgeSide: hit.Side)
                    : null;
            }
            else
                candidate = ClosestPointOnEdge(id, point, tolerance);
            if (candidate is { } found && (closest is null || found.Distance < closest.Value.Distance))
                closest = candidate;
        }
        return closest;
    }
}
