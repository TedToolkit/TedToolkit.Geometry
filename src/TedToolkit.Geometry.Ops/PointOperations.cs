// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/point_identity.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Runs geometric point queries on portable coordinates.</summary>
public static class PointOperations
{
    /// <summary>Checks whether each candidate is a nearby and unambiguous match for the original point at the same index.</summary>
    /// <param name="original">The finite points in their existing order.</param>
    /// <param name="candidates">The proposed matches in the same order.</param>
    /// <param name="relativeTolerance">The positive finite displacement limit relative to one plus the larger point norm.</param>
    /// <param name="candidateBudget">The maximum number of candidate entries inspected, including proposed matches.</param>
    /// <returns>True when each pair satisfies the tolerance and separation requirements. Exhausted work returns false.</returns>
    /// <remarks>A true result certifies correspondence. The candidates still carry their own positions.</remarks>
    /// <inheritdoc cref="PointMatching.HasOrderedNearbyCorrespondence" path="/exception"/>
    public static bool HasOrderedNearbyCorrespondence(ReadOnlySpan<Coordinate2> original, ReadOnlySpan<Coordinate2> candidates,
        double relativeTolerance, int candidateBudget)
    {
        if (original.Length > PointMatching.MaximumOrderedPointCount || original.Length != candidates.Length)
            throw new ArgumentException("Both sets must have the same number of points, up to 20,000.", nameof(candidates));
        var oldPoints = Copy(original);
        var newPoints = Copy(candidates);
        return PointMatching.HasOrderedNearbyCorrespondence(oldPoints, newPoints, relativeTolerance, candidateBudget);

        static Point2d[] Copy(ReadOnlySpan<Coordinate2> coordinates)
        {
            var points = new Point2d[coordinates.Length];
            for (var i = 0; i < points.Length; i++)
                points[i] = new(coordinates[i].X, coordinates[i].Y);
            return points;
        }
    }
}
