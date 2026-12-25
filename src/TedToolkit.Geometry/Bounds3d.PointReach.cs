// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public readonly partial record struct Bounds3d
{
    /// <summary>Checks whether a point may lie within the requested distance of this box.</summary>
    /// <param name="point">The point in the same coordinate system as the box.</param>
    /// <param name="reach">The distance in model units.</param>
    /// <returns>
    /// False if an axis separates the point from the box by more than the reach and rounding allowance.
    /// Empty bounds, nonfinite inputs, negative reach, and coordinate magnitudes above 1e100 return true.
    /// </returns>
    public bool MayReachPoint(Point3d point, double reach)
    {
        // SolidCore geom/extent3d.rs::Extent3d::may_reach_point.
        if (!Min.IsFinite || !Max.IsFinite || !point.IsFinite || !double.IsFinite(reach) ||
            reach < 0 || HasNegativeVolume)
            return true;

        var scale = Math.Max(MaximumMagnitude, point.MaximumMagnitude);
        if (scale > 1e100)
            return true;

        return Contains(point, reach + scale * 1e-6 + 1e-9);
    }
}
