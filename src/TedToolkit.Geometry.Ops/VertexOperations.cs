// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/vertex_meet.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Geometry operations on vertex coordinates and tolerances.</summary>
public static class VertexOperations
{
    /// <inheritdoc cref="Point3d.TryGetMergedTolerance"/>
    /// <param name="point">The retained center.</param>
    public static bool TryGetMergedTolerance(Coordinate3 point, Coordinate3 other, double tolerance, double otherTolerance,
        out double mergedTolerance) =>
        new Point3d(point.X, point.Y, point.Z).TryGetMergedTolerance(new(other.X, other.Y, other.Z), tolerance, otherTolerance,
            out mergedTolerance);
}
