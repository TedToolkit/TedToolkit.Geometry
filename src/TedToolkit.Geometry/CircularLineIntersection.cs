// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the projected circular line intersection in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

internal static class CircularLineIntersection
{
    internal static bool TryIntersectProjected(Frame3d frame, Line3d line, double xScale, double radius,
        Span<double> parameters, out int count, double tolerance)
    {
        count = 0;
        if (parameters.Length < 2)
            throw new ArgumentException("The destination must hold two line parameters.", nameof(parameters));
        ValidateTolerance(tolerance);
        if (!(xScale > 0) || !double.IsFinite(xScale))
            return false;

        var directionLength = line.Direction.Length;
        var dx = frame.XAxis.Dot(line.Direction);
        var dy = frame.YAxis.Dot(line.Direction);
        if (!(directionLength > 0) || !double.IsFinite(directionLength) ||
            double.Hypot(dx, dy) / directionLength < Line3d.EffectiveZero)
            return false;

        var origin = frame.DropToPlane(line.Origin);
        return TryGetParameters(new(origin.X * xScale, origin.Y), new(dx * xScale, dy), radius,
            parameters, out count, tolerance);
    }

    internal static bool TryGetParameters(Point2d origin, Vector2d direction, double radius,
        Span<double> parameters, out int count, double tolerance)
    {
        count = 0;
        var scale = double.Hypot(direction.X, direction.Y);
        if (!(scale > 0) || !double.IsFinite(scale))
            return false;

        var ux = direction.X / scale;
        var uy = direction.Y / scale;
        var projection = -(origin.X * ux + origin.Y * uy);
        var distance = Math.Abs(origin.X * uy - origin.Y * ux);
        if (!double.IsFinite(projection) || !double.IsFinite(distance))
            return false;
        if (distance > radius + tolerance)
            return true;

        if (distance < radius)
        {
            var halfChord = HalfChordLength(radius, distance);
            var first = LineParameter(projection, -halfChord, scale);
            var last = LineParameter(projection, halfChord, scale);
            if (distance <= radius - tolerance ||
                (2 * halfChord > tolerance && EndpointsImproveOnProjection(radius, distance, origin, direction, first, last)))
            {
                if (!double.IsFinite(first) || !double.IsFinite(last))
                    return false;

                parameters[0] = first;
                parameters[1] = last;
                count = 2;
                return true;
            }
        }

        var closest = projection / scale;
        if (!double.IsFinite(closest))
            return false;
        parameters[0] = closest;
        count = 1;
        return true;
    }

    internal static double HalfChordLength(double radius, double distance)
    {
        // Factor the difference of squares without forming either squared value.
        var halfChord = Math.Sqrt(radius - distance) * Math.Sqrt(radius) * Math.Sqrt(1 + distance / radius);
        return Math.Min(radius, halfChord);
    }

    internal static double LineParameter(double projection, double offset, double scale)
    {
        var travel = projection + offset;
        return double.IsFinite(travel) ? travel / scale : projection / scale + offset / scale;
    }

    internal static void ValidateTolerance(double tolerance)
    {
        if (tolerance < 0 || !double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance), "The tolerance must be finite and nonnegative.");
    }

    private static bool EndpointsImproveOnProjection(double radius, double distance,
        Point2d origin, Vector2d direction, double first, double last)
    {
        double RadialError(double parameter)
        {
            var x = Math.FusedMultiplyAdd(parameter, direction.X, origin.X);
            var y = Math.FusedMultiplyAdd(parameter, direction.Y, origin.Y);
            return Math.Abs(double.Hypot(x, y) - radius);
        }

        return Math.Max(RadialError(first), RadialError(last)) <= radius - distance;
    }
}
