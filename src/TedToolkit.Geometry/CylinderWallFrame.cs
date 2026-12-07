// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/surface/cylinder_wall.rs.

namespace TedToolkit.Geometry;

/// <summary>The directions at the line where a plane touches a cylindrical wall.</summary>
/// <param name="Radial">The unit direction from the cylinder axis to the contact line.</param>
/// <param name="Tangent">The direction the profile's horizontal axis follows along the wall.</param>
public readonly record struct CylinderWallFrame(Vector3d Radial, Vector3d Tangent)
{
    /// <summary>Finds the profile frame of a plane touching the wall of a cylinder.</summary>
    /// <param name="planeNormal">The unit normal of the plane.</param>
    /// <param name="axisToPlane">The offset from any point on the cylinder axis to any point on the plane.</param>
    /// <param name="axis">The unit direction of the cylinder axis.</param>
    /// <param name="radius">The finite positive radius of the wall.</param>
    /// <param name="isExteriorWall">True for the exterior wall, false for the inside of a bore.</param>
    /// <param name="tolerance">The finite nonnegative model tolerance. Contact uses ten times this value.</param>
    /// <param name="frame">The radial and tangent directions on success.</param>
    /// <returns>True when the plane is parallel to the axis within the angular threshold and touches the wall within the contact tolerance.</returns>
    /// <remarks>An exterior wall requires the normal to point away from the axis. A bore accepts either normal direction.</remarks>
    public static bool TryCreate(Vector3d planeNormal, Vector3d axisToPlane, Vector3d axis, double radius,
        bool isExteriorWall, double tolerance, out CylinderWallFrame frame)
    {
        frame = default;
        if (!planeNormal.IsFinite || !axisToPlane.IsFinite || !axis.IsFinite || axis == default ||
            !(radius > 0 && double.IsFinite(radius)) || !(tolerance >= 0 && double.IsFinite(tolerance)) ||
            !(Math.Abs(planeNormal.Dot(axis)) <= 1e-8))
            return false;

        var signedDistance = axisToPlane.Dot(planeNormal);
        var contactDistance = isExteriorWall ? signedDistance : Math.Abs(signedDistance);
        if (!double.IsFinite(contactDistance) || Math.Abs(contactDistance - radius) > 10 * tolerance ||
            !planeNormal.TryNormalizeDirection(out var radial))
            return false;

        if (!isExteriorWall && signedDistance < 0)
            radial = radial.Scale(-1);
        frame = new(radial, isExteriorWall ? axis.Cross(radial) : radial.Cross(axis));
        return true;
    }
}
