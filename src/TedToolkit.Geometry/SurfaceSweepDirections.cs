// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's eval/sweep_along.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies how a linearly swept direction lies relative to an analytic surface.</summary>
public static class SurfaceSweepDirections
{
    private const double AngleTolerance = 1e-6;

    /// <summary>Determines whether the sweep direction lies along a plane or follows a cylinder's axis.</summary>
    /// <param name="surface">The surface to classify.</param>
    /// <param name="direction">The model-space direction of travel. Its length has no effect.</param>
    /// <returns>True for a direction along the surface, false for other surfaces or directions, or null for an invalid direction.</returns>
    /// <remarks>The absolute normal component for a plane, or sine of the angle to a cylinder's axis, must be below 10⁻⁶.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static bool? RunsAlong(this ISurface3d surface, Vector3d direction)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!direction.TryNormalizeDirection(out var unit))
            return null;
        return surface switch
        {
            PlanarSurface3d plane => TryReadAxis(plane.AxisU, plane.AxisV, out var normal) &&
                Math.Abs(normal.Dot(unit)) < AngleTolerance,
            CylinderSurface3d cylinder => TryReadAxis(cylinder.Frame.XAxis, cylinder.Frame.YAxis, out var axis) &&
                axis.Cross(unit).Length < AngleTolerance,
            _ => false,
        };
    }

    private static bool TryReadAxis(Vector3d first, Vector3d second, out Vector3d axis)
    {
        axis = default;
        return first.TryNormalizeDirection(out var x) && second.TryNormalizeDirection(out var y) &&
            x.Cross(y).TryNormalizeDirection(out axis);
    }
}
