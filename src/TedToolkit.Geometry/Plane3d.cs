// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the two- and three-plane intersections in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>An oriented plane in three-dimensional space.</summary>
/// <param name="Origin">Any point on the plane.</param>
/// <param name="Normal">The unit normal defining the orientation.</param>
public readonly partial record struct Plane3d(Point3d Origin, Vector3d Normal)
{
    internal bool IsValid => Origin.IsFinite && Math.Abs(Normal.LengthSquared - 1) <= Line3d.EffectiveZero;

    /// <summary>Intersects two oriented planes in a line with unit direction.</summary>
    /// <param name="other">The other plane.</param>
    /// <param name="line">The unique line on success. Its direction follows the ordered cross product of the normals.</param>
    /// <param name="coincident">True when both valid planes describe the same location within tolerance.</param>
    /// <returns>True when a unique finite intersection line exists.</returns>
    public bool TryIntersect(Plane3d other, out Line3d line, out bool coincident)
    {
        line = default;
        coincident = false;
        if (!IsValid || !other.IsValid)
            return false;

        if (!Normal.Cross(other.Normal).TryUnitize(out var direction))
        {
            var offset = other.Origin.OffsetFrom(Origin);
            var tolerance = Line3d.EffectiveZero * (1 + Math.Max(Origin.MaximumMagnitude, other.Origin.MaximumMagnitude));
            coincident = Math.Abs(offset.Dot(Normal)) < tolerance && Math.Abs(offset.Dot(other.Normal)) < tolerance;
            return false;
        }

        var section = new Plane3d(Origin.Midpoint(other.Origin), direction);
        if (!TryIntersect(other, section, out var point))
            return false;

        line = new(point, direction);
        return true;
    }

    /// <summary>Intersects three oriented planes in a unique point.</summary>
    /// <param name="second">The second plane.</param>
    /// <param name="third">The third plane.</param>
    /// <param name="point">The finite intersection point on success.</param>
    /// <returns>True when all planes are valid and their unit normals span three dimensions within tolerance.</returns>
    public bool TryIntersect(Plane3d second, Plane3d third, out Point3d point)
    {
        point = default;
        if (!IsValid || !second.IsValid || !third.IsValid)
            return false;

        var cross = second.Normal.Cross(third.Normal);
        var determinant = Normal.Dot(cross);
        if (Math.Abs(determinant) < Line3d.EffectiveZero)
            return false;

        var numerator = cross.Scale(Normal.Dot(Origin.OffsetFrom(default)))
            .Add(third.Normal.Cross(Normal).Scale(second.Normal.Dot(second.Origin.OffsetFrom(default))))
            .Add(Normal.Cross(second.Normal).Scale(third.Normal.Dot(third.Origin.OffsetFrom(default))));
        var intersection = numerator.Divide(determinant).AsPoint();
        if (!intersection.IsFinite)
            return false;

        point = intersection;
        return true;
    }
}
