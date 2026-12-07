// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/blend/keep_edge_section.rs.

namespace TedToolkit.Geometry;

/// <summary>The wall's direction in the round's cross section.</summary>
/// <param name="FloorComponent">The component along the floor, measured inward.</param>
/// <param name="RiseComponent">The component along the floor normal.</param>
public readonly record struct KeepEdgeWallFrame(double FloorComponent, double RiseComponent);

/// <summary>The wall stations of the two top-edge endpoints and their alignment with the foot.</summary>
/// <param name="FirstStation">The first end's distance up the wall.</param>
/// <param name="LastStation">The last end's distance up the wall.</param>
/// <param name="IsParallel">Whether the top edge is parallel to the wall's foot.</param>
public readonly record struct KeepEdgeTopEdge(double FirstStation, double LastStation, bool IsParallel);

/// <summary>A concave round section that stops on the wall's top edge.</summary>
/// <param name="Height">The wall's height from the floor.</param>
/// <param name="TopStation">The foot-to-top offset along the floor.</param>
/// <param name="Run">The top-to-contact offset along the floor.</param>
/// <param name="CenterStation">The station of the circle center along the floor.</param>
/// <param name="SweepRadians">The positive magnitude of the clockwise sweep from the floor contact.</param>
public readonly record struct KeepEdgeRoundSection(double Height, double TopStation, double Run, double CenterStation, double SweepRadians)
{
    /// <summary>Gets the clockwise arc in floor and height coordinates.</summary>
    public ProfileArc ToArc(double radius) => new(new(CenterStation, radius), radius, -Math.PI / 2, -SweepRadians);
}

/// <summary>The relation of a planar end to the floor and wall foot.</summary>
public enum KeepEdgeEndKind
{
    /// <summary>The prism ends in a plane square to the wall foot.</summary>
    Square,
    /// <summary>The prism can extend to a floor outline on an upright end.</summary>
    Upright,
    /// <summary>The end plane tilts against the floor normal.</summary>
    Tilted,
}

/// <summary>Measures and constructs the cross section for a round that keeps a short wall's top edge.</summary>
public static class KeepEdgeRoundQueries
{
    /// <summary>Gets the direction from the first point to the last, or null for coincident or nonfinite points.</summary>
    public static Vector3d? GetUnitBetween(Point3d first, Point3d last)
    {
        var delta = last.OffsetFrom(first);
        var length = Math.Sqrt(delta.LengthSquared);
        return length > 0 && double.IsFinite(length) ? delta.Divide(length) : null;
    }

    /// <summary>Reads the lean of a wall in a concave corner, or returns null when the two directions do not form one.</summary>
    public static KeepEdgeWallFrame? GetWallFrame(Vector3d intoFloor, Vector3d intoWall, Vector3d floorNormal, Vector3d wallNormal)
    {
        var rising = intoWall.Dot(floorNormal);
        return rising > 1e-9 && intoFloor.Dot(wallNormal) > 1e-9 ? new(intoWall.Dot(intoFloor), rising) : null;
    }

    /// <summary>Measures a point's height above the floor along the leaning wall.</summary>
    public static double GetWallHeight(Point3d edgePoint, Point3d point, Vector3d intoWall, KeepEdgeWallFrame wall) =>
        point.GetSignedProjection(edgePoint, intoWall) * wall.RiseComponent;

    /// <summary>Reads the wall stations and alignment of the top edge, or returns null for a degenerate edge.</summary>
    public static KeepEdgeTopEdge? GetTopEdge(Point3d edgePoint, LineSegment3d top, Vector3d intoWall, Vector3d along)
    {
        if (GetUnitBetween(top.Start, top.End) is not { } direction)
            return null;
        return new(top.Start.GetSignedProjection(edgePoint, intoWall), top.End.GetSignedProjection(edgePoint, intoWall),
            direction.Cross(along).Length <= 1e-6);
    }

    /// <summary>Constructs a circle tangent to the floor and passing through the wall's top edge.</summary>
    /// <returns>The section, or null when the geometry has no real section.</returns>
    public static KeepEdgeRoundSection? GetSection(double wallLength, KeepEdgeWallFrame wall, double radius)
    {
        var height = wallLength * wall.RiseComponent;
        var station = wallLength * wall.FloorComponent;
        var aboveTop = radius - height;
        var squaredRun = radius * radius - aboveTop * aboveTop;
        if (!(squaredRun >= 0))
            return null;
        var run = Math.Sqrt(squaredRun);
        return new(height, station, run, station + run, Math.Atan2(run, aboveTop));
    }

    /// <summary>Tests whether the round section stays on the free side of the wall at the native sample stations.</summary>
    public static bool ClearsWall(KeepEdgeRoundSection section, KeepEdgeWallFrame wall, double radius, double tolerance)
    {
        var arc = section.ToArc(radius);
        for (var i = 0; i <= 16; i++)
        {
            var angle = arc.StartAngleRadians + arc.SweepRadians * i / 16;
            var (sin, cos) = Math.SinCos(angle);
            var point = new Point2d(arc.Center.X + radius * cos, arc.Center.Y + radius * sin);
            if (!(point.X * wall.RiseComponent - point.Y * wall.FloorComponent >= -tolerance))
                return false;
        }
        return true;
    }

    /// <summary>Returns the prism's stations along the section-plane normal, widened by the two axial margins.</summary>
    public static ParameterInterval GetPrismSpan(LineSegment3d edge, Vector3d intoFloor, Vector3d floorNormal,
        Vector3d along, double firstMargin, double lastMargin)
    {
        var normal = intoFloor.Cross(floorNormal);
        var sign = normal.Dot(along) > 0 ? 1 : -1;
        return new(-sign * firstMargin, edge.End.GetSignedProjection(edge.Start, normal) + sign * lastMargin);
    }

    /// <summary>Classifies how a plane at the end of the round meets the floor and edge.</summary>
    public static KeepEdgeEndKind ClassifyPlaneEnd(Vector3d normal, Vector3d floorNormal, Vector3d along)
    {
        if (Math.Abs(normal.Dot(floorNormal)) > 1e-6)
            return KeepEdgeEndKind.Tilted;
        return normal.Cross(along).Length <= 1e-6 ? KeepEdgeEndKind.Square : KeepEdgeEndKind.Upright;
    }

    /// <summary>Tests whether the cylinder defined by the transverse frame axes has an upright axis relative to the floor.</summary>
    public static bool IsCylinderEndUpright(Vector3d axisX, Vector3d axisY, Vector3d floorNormal) =>
        axisX.Cross(axisY).Cross(floorNormal).Length <= 1e-6;
}
