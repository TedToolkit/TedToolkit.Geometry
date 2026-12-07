// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/extent3d.rs::{span_along,distance_to_plane}.

namespace TedToolkit.Geometry;

public readonly partial record struct Bounds3d
{
    /// <summary>Gets the signed range of this box along a direction measured from an origin.</summary>
    /// <param name="origin">The finite point at zero in the projected coordinate.</param>
    /// <param name="direction">The finite projection vector. Its magnitude scales the resulting range.</param>
    /// <param name="range">The minimum and maximum dot products on success, or empty.</param>
    /// <returns>True when a finite bounded box and the given axis yield finite projection values.</returns>
    /// <remarks>The zero vector yields the single coordinate zero for a valid finite box.</remarks>
    public bool TryGetProjectionRange(Point3d origin, Vector3d direction, out ParameterInterval range)
    {
        range = default;
        var min = Min;
        var max = Max;
        if (!IsValid || !IsBounded || !min.IsFinite || !max.IsFinite || !origin.IsFinite || !direction.IsFinite)
            return false;

        var x = Project(min.X, max.X, origin.X, direction.X);
        var y = Project(min.Y, max.Y, origin.Y, direction.Y);
        var z = Project(min.Z, max.Z, origin.Z, direction.Z);
        var low = x.Low + y.Low + z.Low;
        var high = x.High + y.High + z.High;
        if (!(double.IsFinite(low) && double.IsFinite(high)))
            return false;
        range = new(low, high);
        return true;

        static (double Low, double High) Project(double min, double max, double origin, double scale)
        {
            if (scale == 0)
                return default;
            var a = (min - origin) * scale;
            var b = (max - origin) * scale;
            return scale > 0 ? (a, b) : (b, a);
        }
    }

    /// <summary>Gets the signed distance to the nearest point of the box from an oriented plane.</summary>
    /// <param name="planePoint">A finite point on the plane.</param>
    /// <param name="unitNormal">The direction of positive distance, with unit length.</param>
    /// <param name="distance">The signed distance on success. A plane touching or crossing the box gives zero.</param>
    /// <returns>True when the signed distance can be evaluated for the bounded box and valid plane.</returns>
    public bool TryGetSignedDistanceToPlane(Point3d planePoint, Vector3d unitNormal, out double distance)
    {
        distance = 0;
        if (!(Math.Abs(unitNormal.LengthSquared - 1) <= 1e-12) ||
            !TryGetProjectionRange(planePoint, unitNormal, out var range))
            return false;
        if (range.Min > 0)
            distance = range.Min;
        else if (range.Max < 0)
            distance = range.Max;
        return true;
    }
}
