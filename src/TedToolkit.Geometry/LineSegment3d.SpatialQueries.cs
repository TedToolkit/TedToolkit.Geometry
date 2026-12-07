// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded line branches in SolidCore's nurbs/geom.rs. See NOTICE.

namespace TedToolkit.Geometry;

public readonly partial record struct LineSegment3d
{
    /// <summary>Classifies the crossing of the supporting line with the plane over [0, 1].</summary>
    /// <inheritdoc cref="Line3d.Intersect" path="/param[@name='plane']|/returns|/exception"/>
    public LinePlaneIntersection Intersect(Plane3d plane) =>
        Line3d.IntersectCore(Start, ReadSpatialDirection(), plane, new(0, 1));

    /// <summary>Projects a point perpendicularly onto the supporting line without clipping.</summary>
    /// <inheritdoc cref="Line3d.ProjectPoint" path="/param[@name='point']|/exception"/>
    /// <returns>The perpendicular parameter and the projected point if the parameter lies in [0, 1].</returns>
    public (double Parameter, Point3d? Point) ProjectPoint(Point3d point) =>
        Line3d.ProjectPointCore(Start, ReadSpatialDirection(), point, new(0, 1));

    /// <summary>Finds the closest-approach pair of the supporting lines when both points are on their segments.</summary>
    /// <inheritdoc cref="Line3d.FindClosestApproach" path="/param[@name='other']|/returns|/exception"/>
    public LineClosestApproach? FindClosestApproach(LineSegment3d other) =>
        Line3d.FindClosestApproachCore(Start, ReadSpatialDirection(), other.Start, other.ReadSpatialDirection(),
            new(0, 1), new(0, 1));

    private ScaledVector3d ReadSpatialDirection()
    {
        if (!Start.IsFinite || !End.IsFinite)
            throw new ArgumentException("The segment endpoints must be finite.");
        return ScaledVector3d.From(End.OffsetFrom(default)).Subtract(ScaledVector3d.From(Start.OffsetFrom(default)));
    }
}
