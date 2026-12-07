// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts find_face in geom/tools.rs and find_faces in query/api_queries.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Selects the closest face witness in the distance band of the nearest boundary witness.</summary>
    /// <param name="point">The finite query position in model space.</param>
    /// <param name="tolerance">The finite nonnegative distance band in model units.</param>
    /// <returns>The face ID, or null when the near-optimal boundary results contain no face.</returns>
    /// <remarks>The band is relative to the nearest vertex, edge, or face witness. Face membership
    /// uses the kernel's model-space trim tolerance. Equal face distances keep the first face in snapshot order.</remarks>
    /// <exception cref="ArgumentException">The query point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A required distance or projection exceeds the available precision.</exception>
    public BrepFaceId? FindFace(Point3d point, double tolerance = 1e-3)
    {
        foreach (var witness in SearchClosestPoints(point, tolerance, single: false, trimMembershipTolerance: FaceQueryTolerance))
            if (witness.Face is { } face)
                return face;
        return null;
    }
}
