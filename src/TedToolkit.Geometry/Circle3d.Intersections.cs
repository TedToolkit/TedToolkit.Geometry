// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from smgu_CirclePlaneIntersect and smgu_LineCoPlanarCircleIntersect in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Circle3d
{
    /// <summary>Projects an infinite line onto the circle plane and writes up to two natural line parameters in order.</summary>
    /// <returns>False when the projected direction is negligible or the calculation is non-finite.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than two entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radial tolerance is negative or non-finite.</exception>
    public bool TryIntersectProjectedLine(Line3d line, Span<double> parameters, out int count, double tolerance = 0) =>
        CircularLineIntersection.TryIntersectProjected(Frame, line, 1, Radius, parameters, out count, tolerance);

    /// <summary>Writes up to two circle-plane intersections in the direction of the ordered cross product of the normals.</summary>
    /// <param name="plane">The intersecting plane with a unit normal.</param>
    /// <param name="points">A destination with room for two points.</param>
    /// <param name="count">The number of points written.</param>
    /// <param name="coincident">True when the two supporting planes are parallel and their separation is within tolerance.</param>
    /// <param name="tolerance">The tolerance for parallel plane separation or radial separation from the intersection line.</param>
    /// <returns>False for an invalid plane or a non-finite calculation.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than two entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public bool TryIntersectPlane(Plane3d plane, Span<Point3d> points, out int count, out bool coincident, double tolerance = 0)
    {
        count = 0;
        coincident = false;
        if (points.Length < 2)
            throw new ArgumentException("The destination must hold two points.", nameof(points));
        CircularLineIntersection.ValidateTolerance(tolerance);
        if (!plane.IsValid)
            return false;

        var x = plane.Normal.Dot(Frame.XAxis);
        var y = plane.Normal.Dot(Frame.YAxis);
        var normalLength = double.Hypot(x, y);
        var planeOffset = plane.Origin.OffsetFrom(Center).Dot(plane.Normal);
        if (!double.IsFinite(normalLength) || !double.IsFinite(planeOffset))
            return false;

        if (normalLength < Line3d.EffectiveZero)
        {
            coincident = Math.Abs(planeOffset) <= tolerance;
            return true;
        }

        // The plane equation in circle coordinates is x*u + y*v = planeOffset.
        var distance = planeOffset / normalLength;
        if (Math.Abs(distance) > Radius + tolerance)
            return true;
        var normal = new Vector2d(x / normalLength, y / normalLength);
        var lineOrigin = new Point2d(normal.X * distance, normal.Y * distance);
        var lineDirection = new Vector2d(-normal.Y, normal.X);
        Span<double> parameters = stackalloc double[2];
        if (!CircularLineIntersection.TryGetParameters(lineOrigin, lineDirection, Radius, parameters, out var found, tolerance))
            return false;

        Span<Point3d> intersections = stackalloc Point3d[2];
        for (var i = 0; i < found; i++)
        {
            intersections[i] = Frame.EvaluatePlane(lineOrigin.Along(lineDirection, parameters[i]));
            if (!intersections[i].IsFinite)
                return false;
        }

        intersections[..found].CopyTo(points);
        count = found;
        return true;
    }
}
