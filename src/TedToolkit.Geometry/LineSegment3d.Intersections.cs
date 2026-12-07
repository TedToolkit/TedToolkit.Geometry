// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapted from the segment intersection routines in SmGeomUtility.cpp, USD BRep v1.0.2.
// The broad-phase rejection follows Line::segments_apart in curve/line.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct LineSegment3d
{
    /// <summary>Checks whether an axis separates the segments' bounding boxes by more than the tolerance.</summary>
    /// <param name="other">The second segment.</param>
    /// <param name="tolerance">The finite nonnegative allowed gap on each axis.</param>
    /// <returns>True when the bounds prove that the segments cannot meet within the tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public bool AreBoundsDisjoint(LineSegment3d other, double tolerance = 0)
    {
        ValidateTolerance(tolerance);
        return BoundsAreDisjoint(other, tolerance);
    }

    /// <summary>Writes up to two intersection or overlap boundary points on the first segment.</summary>
    /// <returns>The number of points written.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than two entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public int Intersect(LineSegment3d other, Span<Point3d> destination, double tolerance = 0)
    {
        if (destination.Length < 2)
            throw new ArgumentException("The destination must hold two points.", nameof(destination));
        ValidateTolerance(tolerance);
        return IntersectCore(other, destination, Math.Max(tolerance, Line3d.EffectiveZero));
    }

    /// <summary>Intersects the projected chords in a parallel or perspective projection.</summary>
    /// <remarks>
    /// Returned parameters are normalized on the projected chords. In a perspective projection,
    /// these fractions describe positions on the plane.
    /// </remarks>
    /// <returns>False when the projection cannot produce finite projected endpoints.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than two entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public bool TryIntersectProjected(LineSegment3d other, PlaneProjection3d projection,
        Span<(double FirstParameter, double SecondParameter, double Distance)> destination, out int count, double tolerance = 0)
    {
        count = 0;
        if (destination.Length < 2)
            throw new ArgumentException("The destination must hold two parameter pairs.", nameof(destination));
        ValidateTolerance(tolerance);
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Rotation)
            return false;
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Parallel)
            projection = PlaneProjection3d.Parallel(Start, projection.Axis);

        if (!projection.TryProjectPoint(Start, out var firstStart) || !projection.TryProjectPoint(End, out var firstEnd) ||
            !projection.TryProjectPoint(other.Start, out var secondStart) || !projection.TryProjectPoint(other.End, out var secondEnd))
            return false;

        var first = new LineSegment3d(firstStart, firstEnd);
        var second = new LineSegment3d(secondStart, secondEnd);
        count = IntersectProjectedChords(first, second, destination, tolerance);
        return true;
    }

    private int IntersectCore(LineSegment3d other, Span<Point3d> destination, double tolerance)
    {
        if (BoundsAreDisjoint(other, tolerance))
            return 0;
        var count = 0;
        var squaredTolerance = tolerance * tolerance;
        var otherStart = ClosestPointTo(other.Start);
        if (otherStart.Distance <= tolerance)
            AddDistinctPoint(destination, ref count, otherStart.Point, squaredTolerance);
        var otherEnd = ClosestPointTo(other.End);
        if (otherEnd.Distance <= tolerance)
            AddDistinctPoint(destination, ref count, otherEnd.Point, squaredTolerance);
        if (other.ClosestPointTo(Start).Distance <= tolerance)
            AddDistinctPoint(destination, ref count, Start, squaredTolerance);
        if (other.ClosestPointTo(End).Distance <= tolerance)
            AddDistinctPoint(destination, ref count, End, squaredTolerance);

        var firstLine = Line;
        var secondLine = other.Line;
        if (count == 2 || !firstLine.TryGetClosestParameters(secondLine, out var parameters))
            return count;

        var first = Math.Clamp(parameters.FirstParameter, 0, 1);
        var closestFirst = firstLine.Evaluate(first);
        var second = first == parameters.FirstParameter
            ? parameters.SecondParameter
            : secondLine.ClosestParameterTo(closestFirst);
        var clampedSecond = Math.Clamp(second, 0, 1);
        var closestSecond = secondLine.Evaluate(clampedSecond);
        if (clampedSecond != second)
            closestFirst = ClosestPointTo(closestSecond).Point;

        var distance = Math.Sqrt(closestFirst.OffsetFrom(closestSecond).LengthSquared);
        if (distance > tolerance)
            return count;

        if (count == 1)
        {
            var distanceToEndpoint = Math.Sqrt(closestFirst.OffsetFrom(destination[0]).LengthSquared);
            if (distanceToEndpoint > 2 * tolerance && distanceToEndpoint < 100 * distance)
            {
                destination[1] = closestFirst;
                return 2;
            }
        }

        destination[0] = closestFirst;
        return 1;
    }

    private bool BoundsAreDisjoint(LineSegment3d other, double tolerance) =>
        new Bounds3d(Start, End).IsDisjointFrom(new(other.Start, other.End), tolerance);

    private static void AddDistinctPoint(Span<Point3d> points, ref int count, Point3d point, double squaredTolerance)
    {
        if (count == 2)
            return;
        for (var i = 0; i < count; i++)
        {
            if (point.OffsetFrom(points[i]).LengthSquared < squaredTolerance)
                return;
        }
        points[count++] = point;
    }

    private static int IntersectProjectedChords(LineSegment3d first, LineSegment3d second,
        Span<(double FirstParameter, double SecondParameter, double Distance)> destination, double tolerance)
    {
        var squaredTolerance = tolerance * tolerance;
        var firstCollapsed = first.End.OffsetFrom(first.Start).LengthSquared < squaredTolerance;
        var secondCollapsed = second.End.OffsetFrom(second.Start).LengthSquared < squaredTolerance;
        if (firstCollapsed && secondCollapsed)
        {
            var squared = first.Start.OffsetFrom(second.Start).LengthSquared;
            if (squared > squaredTolerance)
                return 0;
            var distance = Math.Sqrt(squared);
            destination[0] = (0, 0, distance);
            destination[1] = (1, 1, distance);
            return 2;
        }

        if (firstCollapsed)
        {
            var closest = second.ClosestPointTo(first.Start);
            if (closest.Distance > tolerance)
                return 0;
            destination[0] = (0, closest.Parameter, closest.Distance);
            return 1;
        }
        if (secondCollapsed)
        {
            var closest = first.ClosestPointTo(second.Start);
            if (closest.Distance > tolerance)
                return 0;
            destination[0] = (closest.Parameter, 0, closest.Distance);
            return 1;
        }

        Span<Point3d> points = stackalloc Point3d[2];
        var count = first.IntersectCore(second, points, Math.Max(tolerance, Line3d.EffectiveZero));
        for (var i = 0; i < count; i++)
        {
            var firstParameter = first.ClosestPointTo(points[i]).Parameter;
            var secondProjection = second.ClosestPointTo(points[i]);
            destination[i] = (firstParameter, secondProjection.Parameter, secondProjection.Distance);
        }
        return count;
    }
}
