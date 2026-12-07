// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts geom/plane_height.rs in SolidCore.

namespace TedToolkit.Geometry;

/// <summary>Identifies the point and starting segment of a polyline's departure from a plane.</summary>
/// <param name="SegmentIndex">The zero-based index of the segment's first vertex.</param>
/// <param name="Point">The crossing or the last vertex within the plane tolerance.</param>
public readonly record struct PolylinePlaneDeparture(int SegmentIndex, Point3d Point);

public readonly partial record struct Plane3d
{
    /// <summary>Tests whether the plane is perpendicular to a unit direction at the given height.</summary>
    /// <param name="origin">The point from which height is measured.</param>
    /// <param name="direction">The unit direction of increasing height.</param>
    /// <param name="height">The signed distance along the direction.</param>
    /// <param name="tolerance">The nonnegative model-space height tolerance.</param>
    /// <returns>Whether either orientation of the plane lies at the specified height.</returns>
    public bool IsAtHeight(Point3d origin, Vector3d direction, double height, double tolerance) =>
        IsValid && Math.Abs(direction.LengthSquared - 1) <= Line3d.EffectiveZero &&
        Normal.Cross(direction).Length < 1e-9 &&
        Math.Abs(Origin.OffsetFrom(origin).Dot(direction) - height) <= tolerance;

    /// <summary>Tests whether a point lies within the model-space tolerance of the plane.</summary>
    public bool Contains(Point3d point, double tolerance) =>
        IsValid && Math.Abs(point.OffsetFrom(Origin).Dot(Normal)) <= tolerance;

    /// <summary>Tests whether a polygon's normal points the same way and every vertex lies on the plane.</summary>
    /// <param name="normal">The unit normal of the polygon.</param>
    /// <param name="corners">The vertices of the polygon. The span must contain at least one vertex.</param>
    /// <param name="tolerance">The nonnegative model-space distance tolerance.</param>
    /// <returns>Whether the oriented polygon lies on the plane within tolerance.</returns>
    public bool ContainsOrientedFace(Vector3d normal, ReadOnlySpan<Point3d> corners, double tolerance)
    {
        if (!IsValid || corners.IsEmpty || !(Normal.Dot(normal) > 1 - 1e-9) ||
            !(Math.Abs(normal.LengthSquared - 1) <= Line3d.EffectiveZero))
            return false;
        foreach (var corner in corners)
            if (!(Math.Abs(corner.OffsetFrom(Origin).Dot(Normal)) <= tolerance))
                return false;
        return true;
    }

    /// <summary>Tests whether two section normals face opposite directions along the step between their centers.</summary>
    /// <param name="previousNormal">The previous section's normal.</param>
    /// <param name="previousCenter">The previous section's center.</param>
    /// <param name="normal">The current section's normal.</param>
    /// <param name="center">The current section's center.</param>
    /// <returns>Whether both normals have nonzero projections along the step and their signs differ.</returns>
    public static bool SectionsFaceBack(Vector3d previousNormal, Point3d previousCenter, Vector3d normal, Point3d center)
    {
        var step = center.OffsetFrom(previousCenter);
        var first = previousNormal.Dot(step);
        var second = normal.Dot(step);
        return (first < 0 && second > 0) || (first > 0 && second < 0);
    }

    /// <summary>Finds where a polyline leaves or crosses the plane, in traversal order.</summary>
    /// <param name="points">The successive vertices of the polyline.</param>
    /// <param name="tolerance">The nonnegative model-space distance marking vertices on the plane.</param>
    /// <returns>The point and segment index of each departure. An arrival at an on-plane vertex is skipped.</returns>
    public PolylinePlaneDeparture[] FindPolylineDepartures(ReadOnlySpan<Point3d> points, double tolerance)
    {
        if (!IsValid || points.Length < 2 || !(tolerance >= 0 && double.IsFinite(tolerance)))
            return [];
        var result = new List<PolylinePlaneDeparture>();
        var previous = points[0].OffsetFrom(Origin).Dot(Normal);
        for (var i = 1; i < points.Length; i++)
        {
            var current = points[i].OffsetFrom(Origin).Dot(Normal);
            if (double.IsFinite(previous) && double.IsFinite(current) && Math.Abs(current) > tolerance)
            {
                var start = points[i - 1];
                if (Math.Abs(previous) <= tolerance)
                    result.Add(new(i - 1, start));
                else if ((previous < 0) != (current < 0))
                {
                    var end = points[i];
                    var factor = previous / (previous - current);
                    result.Add(new(i - 1, start.Along(end.OffsetFrom(start), factor)));
                }
            }
            previous = current;
        }
        return result.ToArray();
    }
}
