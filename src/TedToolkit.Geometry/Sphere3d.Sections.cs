// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from smgu_SphereCircleSphereCircleIntersect in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Sphere3d
{
    /// <summary>Intersects the circles cut out by two planes on this sphere.</summary>
    /// <param name="first">The plane defining the first circular section.</param>
    /// <param name="second">The plane defining the second circular section.</param>
    /// <param name="points">A destination with room for two points.</param>
    /// <param name="count">The number of written points. A near miss within tolerance returns a point on the first section.</param>
    /// <param name="coincident">True when the two non-point sections coincide within tolerance. Coincidence writes no points.</param>
    /// <param name="tolerance">The nonnegative spatial tolerance between the two sections.</param>
    /// <remarks>Two crossings are ordered in descending position along the cross product of the first and second plane normals.</remarks>
    /// <returns>False for invalid geometry or when the intersection calculation is unrepresentable.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than two entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public bool TryIntersectSections(Plane3d first, Plane3d second, Span<Point3d> points, out int count, out bool coincident,
        double tolerance = 0)
    {
        count = 0;
        coincident = false;
        if (points.Length < 2)
            throw new ArgumentException("The destination must hold two points.", nameof(points));
        CircularLineIntersection.ValidateTolerance(tolerance);
        if (!Center.IsFinite || !double.IsFinite(Radius) || Radius < 0 || !first.IsValid || !second.IsValid)
            return false;

        var firstNormal = first.Normal.Divide(first.Normal.Length);
        var secondNormal = second.Normal.Divide(second.Normal.Length);
        var firstDistance = first.Origin.OffsetFrom(Center).Dot(firstNormal);
        var secondDistance = second.Origin.OffsetFrom(Center).Dot(secondNormal);
        if (!double.IsFinite(firstDistance) || !double.IsFinite(secondDistance))
            return false;
        if (Math.Abs(firstDistance) > Radius || Math.Abs(secondDistance) > Radius)
            return true;

        var firstCenter = firstNormal.Scale(firstDistance).AsPoint();
        var secondCenter = secondNormal.Scale(secondDistance).AsPoint();
        var firstRadius = SectionRadius(firstDistance);
        var secondRadius = SectionRadius(secondDistance);
        var parallel = !firstNormal.Cross(secondNormal).TryUnitize(out var axis);
        if (parallel)
        {
            var alignedDistance = firstNormal.Dot(secondNormal) < 0 ? -secondDistance : secondDistance;
            var gap = double.Hypot(firstDistance - alignedDistance, firstRadius - secondRadius);
            if (gap > tolerance)
                return true;
            if (firstRadius > 0 && secondRadius > 0)
            {
                coincident = true;
                return true;
            }
            var sample = firstCenter;
            if (firstRadius > 0)
            {
                if (!Frame3d.TryCreateFromStep(firstCenter, firstNormal, default, out var frame))
                    return false;
                sample = firstCenter.Along(frame.XAxis, firstRadius);
            }
            return TryWriteSectionPoint(sample, points, out count);
        }

        var firstPlane = new Plane3d(firstCenter, firstNormal);
        var secondPlane = new Plane3d(secondCenter, secondNormal);
        if (!firstPlane.TryIntersect(secondPlane, out var line, out _))
            return false;

        // The planes and their line are expressed relative to the sphere center.
        var fromCenter = line.Origin.OffsetFrom(default);
        var foot = line.Origin.Along(line.Direction, -fromCenter.Dot(line.Direction));
        var lineDistance = foot.OffsetFrom(default).Length;
        if (!double.IsFinite(lineDistance))
            return false;

        var roundoff = 8 * Roundoff * Radius;
        if (firstRadius > 0 && secondRadius > 0 && Radius - lineDistance > roundoff)
        {
            var halfChord = CircularLineIntersection.HalfChordLength(Radius, lineDistance);
            var worldFoot = Center.Along(foot.OffsetFrom(default), 1);
            var positive = worldFoot.Along(line.Direction, halfChord);
            var negative = worldFoot.Along(line.Direction, -halfChord);
            if (!positive.IsFinite || !negative.IsFinite)
                return false;
            points[0] = positive;
            points[1] = negative;
            count = 2;
            return true;
        }

        var firstAxis = axis.Cross(firstNormal);
        var secondAxis = secondNormal.Cross(axis);
        Span<Point3d> firstCandidates = [firstCenter.Along(firstAxis, firstRadius), firstCenter.Along(firstAxis, -firstRadius)];
        Span<Point3d> secondCandidates = [secondCenter.Along(secondAxis, secondRadius), secondCenter.Along(secondAxis, -secondRadius)];
        var closest = default(Point3d);
        var minimum = double.PositiveInfinity;
        foreach (var a in firstCandidates)
        {
            foreach (var b in secondCandidates)
            {
                var distance = a.OffsetFrom(b).Length;
                if (distance >= minimum)
                    continue;
                minimum = distance;
                closest = a;
            }
        }

        if (minimum > Math.Max(tolerance, roundoff))
            return true;
        return TryWriteSectionPoint(closest, points, out count);
    }

    private double SectionRadius(double signedDistance)
    {
        var distance = Math.Abs(signedDistance);
        return distance < Radius ? CircularLineIntersection.HalfChordLength(Radius, distance) : 0;
    }

    private bool TryWriteSectionPoint(Point3d relative, Span<Point3d> points, out int count)
    {
        count = 0;
        var point = Center.Along(relative.OffsetFrom(default), 1);
        if (!point.IsFinite)
            return false;
        points[0] = point;
        count = 1;
        return true;
    }
}
