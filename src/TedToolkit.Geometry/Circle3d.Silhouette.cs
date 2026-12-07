// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smgu_CircleFindSilhouettePoints in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Circle3d
{
    /// <summary>Finds the two circle points whose tangents are parallel to the direction projected onto the circle plane.</summary>
    /// <returns>False for a point circle, a negligible projected direction, or a non-finite calculation.</returns>
    public bool TryGetParallelSilhouette(Vector3d direction, out (Point3d First, Point3d Second) points)
    {
        points = default;
        if (Radius == 0 || !direction.TryNormalizeDirection(out var unit) ||
            !Frame.ZAxis.Cross(unit).TryUnitize(out var radial))
            return false;

        var first = Center.Along(radial, Radius);
        var second = Center.Along(radial, -Radius);
        if (!first.IsFinite || !second.IsFinite)
            return false;

        points = (first, second);
        return true;
    }

    /// <summary>Finds the two tangent points from the projection of an eye point onto the circle plane.</summary>
    /// <returns>False when the projected eye is inside or on the circle, the radius is zero, or the results are non-finite.</returns>
    public bool TryGetPerspectiveSilhouette(Point3d eye, out (Point3d First, Point3d Second) points)
    {
        points = default;
        var view = Frame.DropToPlane(eye);
        var distance = double.Hypot(view.X, view.Y);
        if (Radius == 0 || !double.IsFinite(distance) || distance <= Radius)
            return false;

        var x = view.X / distance;
        var y = view.Y / distance;
        var cosine = Radius / distance;
        var sine = Math.Sqrt(((distance - Radius) / distance) * (1 + cosine));
        var first = Frame.EvaluatePlane(new(Radius * (x * cosine - y * sine), Radius * (y * cosine + x * sine)));
        var second = Frame.EvaluatePlane(new(Radius * (x * cosine + y * sine), Radius * (y * cosine - x * sine)));
        if (!first.IsFinite || !second.IsFinite)
            return false;

        points = (first, second);
        return true;
    }
}
