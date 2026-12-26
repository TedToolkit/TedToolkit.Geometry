// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/plane_geom.rs::PlaneGeom::matches_oriented_face.

namespace TedToolkit.Geometry;

public sealed partial class PlanarSurface3d
{
    /// <summary>Determines whether a planar face point and its unit normal agree with this oriented plane.</summary>
    /// <param name="point">A point on the face.</param>
    /// <param name="normal">The face's oriented unit normal.</param>
    /// <param name="minimumAlignment">The exclusive lower bound on the normal dot product.</param>
    /// <param name="maximumHeight">The inclusive upper bound on absolute perpendicular distance.</param>
    /// <returns>True when the orientation and perpendicular height satisfy both bounds.</returns>
    public bool MatchesOrientedFace(Point3d point, Vector3d normal, double minimumAlignment, double maximumHeight)
    {
        var planeNormal = Normal;
        return normal.Dot(planeNormal) > minimumAlignment &&
            Math.Abs(point.OffsetFrom(Origin).Dot(planeNormal)) <= maximumHeight;
    }
}
