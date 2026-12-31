// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/vector.rs::{direction_between, reach_along, arc_reach_along}.

namespace TedToolkit.Geometry;

/// <summary>Extrema of the signed projection onto a direction through the origin.</summary>
/// <param name="Near">The smallest signed projection.</param>
/// <param name="Far">The largest signed projection.</param>
/// <param name="AtFar">The first candidate with the largest projection.</param>
public readonly record struct DirectionalReach(double Near, double Far, Point3d AtFar)
{
    /// <summary>Finds the unit vector from one point to another. Coincident points and nonfinite differences fail.</summary>
    public static bool TryGetDirection(Point3d from, Point3d to, out Vector3d direction) =>
        to.OffsetFrom(from).TryNormalizeDirection(out direction);

    /// <summary>Projects a point sequence, keeping the first maximum. Empty input and nonfinite projections fail.</summary>
    /// <remarks>Pass a unit direction for distances in model units. A zero direction gives the first point.</remarks>
    public static bool TryMeasure(ReadOnlySpan<Point3d> points, Vector3d direction, out DirectionalReach reach)
    {
        reach = default;
        if (points.IsEmpty)
            return false;

        var near = double.PositiveInfinity;
        var far = double.NegativeInfinity;
        var atFar = default(Point3d);
        foreach (var point in points)
        {
            var projection = point.GetSignedProjection(default, direction);
            if (!double.IsFinite(projection))
                return false;
            near = Math.Min(near, projection);
            if (projection > far)
            {
                far = projection;
                atFar = point;
            }
        }

        reach = new(near, far, atFar);
        return true;
    }

    /// <summary>Measures the projection of a circular arc with unordered endpoints and a known midpoint.</summary>
    /// <param name="center">The center of the circle.</param>
    /// <param name="axis">The unit normal defining positive rotation.</param>
    /// <param name="radius">The positive radius.</param>
    /// <param name="span">The positive sweep in radians. One turn or more covers the circle.</param>
    /// <param name="first">The first endpoint, or the seam of a complete circle.</param>
    /// <param name="second">The opposite endpoint of the interval, ignored for a complete circle.</param>
    /// <param name="midpoint">The halfway point, used to distinguish complementary arcs.</param>
    /// <param name="direction">The projection direction, normally a unit vector.</param>
    /// <param name="tolerance">The permitted distance to the endpoint and midpoint.</param>
    /// <param name="reach">The extrema and a maximizing point on success.</param>
    /// <returns>Whether a compatible arc and finite projections were found.</returns>
    public static bool TryMeasureArc(Point3d center, Vector3d axis, double radius, double span,
        Point3d first, Point3d second, Point3d midpoint, Vector3d direction, double tolerance,
        out DirectionalReach reach)
    {
        reach = default;
        if (!(double.IsFinite(radius) && radius > 0 && double.IsFinite(span) && span > 0 && double.IsFinite(tolerance)))
            return false;

        const double fullTurn = Math.Tau - 1e-12;
        if (!TryStart(first, second, out var radial) &&
            (span >= fullTurn || !TryStart(second, first, out radial)))
            return false;

        var tangent = axis.Cross(radial);
        Span<Point3d> candidates = stackalloc Point3d[4];
        candidates[0] = At(radial, 0);
        candidates[1] = At(radial, Math.Min(span, Math.Tau));
        var count = 2;
        var a = radial.Dot(direction);
        var b = tangent.Dot(direction);
        if (double.Hypot(a, b) * radius > 0)
        {
            // The projected radius is r(a cos t + b sin t). Its other extremum is half a turn later.
            var peak = Math.Atan2(b, a);
            if (peak < 0)
                peak += Math.Tau;
            var trough = (peak + Math.PI) % Math.Tau;
            if (peak <= span)
                candidates[count++] = At(radial, peak);
            if (trough <= span)
                candidates[count++] = At(radial, trough);
        }
        return TryMeasure(candidates[..count], direction, out reach);

        bool TryStart(Point3d start, Point3d end, out Vector3d unit)
        {
            var delta = start.OffsetFrom(center);
            var planar = delta.Subtract(axis.Scale(delta.Dot(axis)));
            var squared = planar.LengthSquared;
            unit = default;
            if (squared < 1e-24)
                return false;
            unit = Math.Abs(squared - 1) > 1e-24 ? planar.Divide(Math.Sqrt(squared)) : planar;
            return span >= fullTurn ||
                At(unit, span).OffsetFrom(end).LengthSquared <= tolerance * tolerance &&
                At(unit, span / 2).OffsetFrom(midpoint).LengthSquared <= tolerance * tolerance;
        }

        Point3d At(Vector3d start, double t)
        {
            var (sin, cos) = Math.SinCos(t);
            return center.Along(start.Scale(radius * cos).Add(axis.Cross(start).Scale(radius * sin)), 1);
        }
    }
}
