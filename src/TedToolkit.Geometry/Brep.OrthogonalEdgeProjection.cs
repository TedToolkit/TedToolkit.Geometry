// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts directed bounded edge projection from SolidCore's prism/read.rs and solidcore-ops/src/spline_projection.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Projects selected edges orthogonally into a plane using their stored source intervals.</summary>
    /// <param name="edges">The edge IDs in requested result order.</param>
    /// <param name="target">The orthonormal target frame.</param>
    /// <param name="requireParallel">Whether each projected edge must lie in a plane parallel to the target.</param>
    /// <param name="tolerance">The positive finite model tolerance, or null to use the body tolerance.</param>
    /// <returns>One slot per ID. An invalid ID, absent endpoint, or unavailable exact image leaves a null slot.</returns>
    /// <exception cref="ArgumentException">The target frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public BoundedCurveProjection?[] ProjectEdgesOntoPlane(ReadOnlySpan<BrepEdgeId> edges, Frame3d target,
        bool requireParallel = false, double? tolerance = null)
    {
        var distance = tolerance ?? Tolerance;
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!target.IsValid() || !target.Origin.IsFinite)
            throw new ArgumentException("A finite orthonormal target frame is required.", nameof(target));

        var results = new BoundedCurveProjection?[edges.Length];
        var options = new BoundedCurveProjectionOptions(RequireParallel: requireParallel, Tolerance: distance);
        for (var i = 0; i < edges.Length; i++)
        {
            var index = edges[i].Index;
            if ((uint)index >= (uint)_edges.Length)
                continue;
            var edge = _edges[index];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || edge.Interval.Length <= 0)
                continue;
            edge.Curve.TryProjectOntoPlane(edge.CurveLabel, edge.Interval, target, out results[i], options,
                (GetVertex(start).Point, GetVertex(end).Point));
        }
        return results;
    }
}
