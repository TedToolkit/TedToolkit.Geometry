// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from smgu_CircleCoPlanarCircleIntersect in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Circle3d
{
    /// <summary>Intersects this circle with a parallel circle after projecting the latter onto this circle's plane.</summary>
    /// <param name="other">A circle with a parallel or antiparallel normal.</param>
    /// <param name="points">A destination with room for two points.</param>
    /// <param name="count">The number of written points.</param>
    /// <param name="coincident">Whether the projected circles coincide within tolerance. Coincidence writes no points.</param>
    /// <param name="tolerance">The nonnegative distance tolerance in the projection plane.</param>
    /// <remarks>Two crossings are ordered from the side of the center-to-center direction crossed with this circle's normal.</remarks>
    /// <returns>False for nonparallel normals or an unrepresentable calculation.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than two entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public bool TryIntersectProjectedCircle(Circle3d other, Span<Point3d> points, out int count, out bool coincident,
        double tolerance = 0)
    {
        count = 0;
        coincident = false;
        if (points.Length < 2)
            throw new ArgumentException("The destination must hold two points.", nameof(points));
        CircularLineIntersection.ValidateTolerance(tolerance);
        if (Frame.ZAxis.Cross(other.Frame.ZAxis).Length >= Line3d.EffectiveZero)
            return false;

        var offset = Frame.DropToPlane(other.Center);
        var separation = double.Hypot(offset.X, offset.Y);
        if (!double.IsFinite(separation))
            return false;

        if (Radius == 0 && other.Radius == 0)
        {
            if (separation > tolerance)
                return true;
            var midpoint = Frame.EvaluatePlane(new(offset.X / 2, offset.Y / 2));
            if (!midpoint.IsFinite)
                return false;
            points[0] = midpoint;
            count = 1;
            return true;
        }

        var largerRadius = Math.Max(Radius, other.Radius);
        var smallerRadius = Math.Min(Radius, other.Radius);
        var radiusDifference = largerRadius - smallerRadius;
        if (separation + radiusDifference <= tolerance)
        {
            coincident = true;
            return true;
        }

        var outsideGap = (separation - largerRadius) - smallerRadius;
        var insideGap = radiusDifference - separation;
        if (separation == 0 || outsideGap > tolerance || insideGap > tolerance)
            return true;

        var ux = offset.X / separation;
        var uy = offset.Y / separation;
        var halfSum = largerRadius / 2 + smallerRadius / 2;
        if (Math.Max(outsideGap, insideGap) >= 0)
        {
            var along = outsideGap >= insideGap
                ? separation / 2 + (Radius - other.Radius) / 2
                : separation / 2 + Math.CopySign(halfSum, Radius - other.Radius);
            var tangent = Frame.EvaluatePlane(new(ux * along, uy * along));
            if (!tangent.IsFinite)
                return false;
            points[0] = tangent;
            count = 1;
            return true;
        }

        // The bisector position and Heron altitude avoid squaring radii and subtracting their squares.
        var alongBisector = separation / 2 + ((Radius - other.Radius) / separation) * halfSum;
        var triangleFactor = Math.Sqrt(((separation - radiusDifference) / separation) * (1 + radiusDifference / separation));
        var height = CircularLineIntersection.HalfChordLength(halfSum, separation / 2) * triangleFactor;
        var first = Frame.EvaluatePlane(new(ux * alongBisector + uy * height, uy * alongBisector - ux * height));
        var second = Frame.EvaluatePlane(new(ux * alongBisector - uy * height, uy * alongBisector + ux * height));
        if (!first.IsFinite || !second.IsFinite)
            return false;

        points[0] = first;
        points[1] = second;
        count = 2;
        return true;
    }
}
