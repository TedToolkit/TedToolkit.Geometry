// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/api_queries.rs::faces_closest_distances_within, find_edge, find_faces and error/query.rs.

namespace TedToolkit.Geometry;

/// <summary>A named failure from a boundary-representation point query.</summary>
public enum BrepPointQueryFailure
{
    /// <summary>The broad-phase reach must be finite and nonnegative.</summary>
    InvalidReach,
    /// <summary>The boundary search found no edge for the point.</summary>
    NoEdgeAtPoint,
    /// <summary>The near-optimal boundary witnesses contained no face for the point.</summary>
    NoFaceAtPoint,
}

public sealed partial class Brep
{
    /// <summary>Gets the distance to each trimmed face for points inside that face's loose bounds expanded by the reach.</summary>
    /// <param name="faces">The face IDs in the requested output order.</param>
    /// <param name="points">The model-space query points, one per output column. Candidates for projection must be finite.</param>
    /// <param name="reach">The finite nonnegative padding of the loose bounds in model units.</param>
    /// <param name="distances">One row per face. Entries outside the expanded bounds or without a witness are null.
    /// Entries inside the bounds hold the measured distance even when it exceeds the reach.</param>
    /// <param name="failure">The named input failure on rejection, otherwise null.</param>
    /// <param name="cancellationToken">Cancels the whole batch.</param>
    /// <returns>True when the batch finished, including when one or both input spans are empty.</returns>
    public bool TryGetFacePointDistances(ReadOnlySpan<BrepFaceId> faces, ReadOnlySpan<Point3d> points, double reach,
        out double?[][] distances, out BrepPointQueryFailure? failure, CancellationToken cancellationToken = default)
    {
        distances = [];
        if (!(reach >= 0 && double.IsFinite(reach)))
        {
            failure = BrepPointQueryFailure.InvalidReach;
            return false;
        }
        failure = null;
        cancellationToken.ThrowIfCancellationRequested();
        var result = new double?[faces.Length][];
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = faces[i];
            var bounds = GetFaceBounds(face, BrepBoundsMode.Loose);
            var tolerance = GetFace(face).Tolerance;
            var row = new double?[points.Length];
            for (var j = 0; j < points.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (bounds.Contains(points[j], reach))
                    row[j] = ClosestPointOnFace(face, points[j], tolerance)?.Distance;
            }
            result[i] = row;
        }
        distances = result;
        return true;
    }

    /// <summary>Picks the nearest edge and reports a named failure when no edge supplies a witness.</summary>
    public bool TryFindEdge(Point3d point, out BrepClosestPoint pick, out BrepPointQueryFailure? failure)
    {
        var result = ClosestEdgeTo(point);
        pick = result.GetValueOrDefault();
        failure = result.HasValue ? null : BrepPointQueryFailure.NoEdgeAtPoint;
        return result.HasValue;
    }

    /// <summary>Picks a face in the near-optimal distance band and reports a named failure when none qualifies.</summary>
    public bool TryFindFace(Point3d point, out BrepFaceId face, out BrepPointQueryFailure? failure, double tolerance = 1e-3)
    {
        var result = FindFace(point, tolerance);
        face = result.GetValueOrDefault();
        failure = result.HasValue ? null : BrepPointQueryFailure.NoFaceAtPoint;
        return result.HasValue;
    }
}
