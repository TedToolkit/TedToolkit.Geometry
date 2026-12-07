// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/mid_sheet.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Material between two thin-wall supports.</summary>
public abstract record MidSheetWall
{
    /// <summary>The slab the given thickness behind an outward plane.</summary>
    public sealed record Flat(Plane3d Face, double Thickness) : MidSheetWall;

    /// <summary>The wedge behind both outward planes.</summary>
    public sealed record Drafted(Plane3d First, Plane3d Second) : MidSheetWall;

    /// <summary>The cylindrical shell between the given radii about its axis.</summary>
    public sealed record Round(Line3d Axis, double InnerRadius, double OuterRadius) : MidSheetWall;
}

/// <summary>Wall containment, measurements, and planar preparations for mid-sheets.</summary>
public static class MidSheetGeometry3d
{
    /// <summary>The maximum input count for a polygon or a wall point query.</summary>
    public const int MaximumPoints = 1_000_000;

    /// <summary>Tests whether all the points lie within the wall's thickness and the given slack.</summary>
    /// <param name="wall">The slab, wedge, or cylindrical shell.</param>
    /// <param name="points">The finite points to test.</param>
    /// <param name="slack">The finite nonnegative distance permitted beyond either wall face.</param>
    /// <param name="holds">Whether the valid wall contains every point. An empty point set is contained.</param>
    /// <returns>Whether the query and wall are valid.</returns>
    public static bool TryWallHolds(MidSheetWall wall, ReadOnlySpan<Point3d> points, double slack, out bool holds)
    {
        holds = false;
        if (points.Length > MaximumPoints || !(slack >= 0 && double.IsFinite(slack)))
            return false;
        foreach (var point in points)
            if (!point.IsFinite)
                return false;
        switch (wall)
        {
            case MidSheetWall.Flat flat when flat.Thickness > 0 && double.IsFinite(flat.Thickness) &&
                                             TryGetPlaneNormal(flat.Face, out var normal):
                holds = InSlab(points, flat.Face.Origin, normal, flat.Thickness, slack);
                return true;
            case MidSheetWall.Drafted draft when TryGetPlaneNormal(draft.First, out var first) &&
                                                 TryGetPlaneNormal(draft.Second, out var second):
                holds = BehindPlanes(points, draft.First.Origin, first, draft.Second.Origin, second, slack);
                return true;
            case MidSheetWall.Round round when round.Axis.Origin.IsFinite && round.Axis.Direction.TryUnitize(out var axis) &&
                                               round.InnerRadius > 0 && round.OuterRadius > round.InnerRadius && double.IsFinite(round.OuterRadius):
                holds = InShell(points, round.Axis.Origin, axis, round.InnerRadius - slack, round.OuterRadius + slack);
                return true;
            default:
                return false;
        }
    }

    /// <summary>Measures the unsigned vector area of a polygon in its traversal order.</summary>
    /// <remarks>A simple planar polygon yields its planar area. For nonplanar corners, the vector area measures the projected polygon.</remarks>
    /// <returns>Whether the points are valid and the area is finite. Fewer than three corners yield zero.</returns>
    public static bool TryGetPolygonArea(ReadOnlySpan<Point3d> corners, out double area)
    {
        area = default;
        if (corners.Length > MaximumPoints)
            return false;
        foreach (var corner in corners)
            if (!corner.IsFinite)
                return false;
        if (corners.Length < 3)
            return true;
        var origin = corners[0];
        var previous = corners[1].OffsetFrom(origin);
        var sum = default(Vector3d);
        for (var i = 2; i < corners.Length; i++)
        {
            var next = corners[i].OffsetFrom(origin);
            sum = sum.Add(previous.Cross(next));
            previous = next;
        }
        var result = sum.Scale(.5).Length;
        if (!double.IsFinite(result))
            return false;
        area = result;
        return true;
    }

    /// <summary>Projects a finite point onto a plane along its nonzero normal.</summary>
    public static bool TryProjectToPlane(Plane3d plane, Point3d point, out Point3d projected)
    {
        projected = default;
        try
        {
            projected = plane.ProjectPoint(point);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Reads a point's signed coordinates along the two frame axes relative to their origin.</summary>
    public static bool TryReadInFrame(Point3d origin, Vector3d x, Vector3d y, Point3d point, out Point2d coordinates)
    {
        coordinates = default;
        if (!point.IsFinite || !origin.IsFinite || !x.IsFinite || !y.IsFinite)
            return false;
        var offset = point.OffsetFrom(origin);
        var uv = new Point2d(offset.Dot(x), offset.Dot(y));
        if (!uv.IsFinite)
            return false;
        coordinates = uv;
        return true;
    }

    /// <summary>Maps two coordinates to a spatial point along the frame's two axes.</summary>
    public static bool TryReadFromFrame(Point3d origin, Vector3d x, Vector3d y, Point2d coordinates, out Point3d point)
    {
        point = default;
        if (!coordinates.IsFinite || !origin.IsFinite || !x.IsFinite || !y.IsFinite)
            return false;
        var world = origin.Along(x, coordinates.X).Along(y, coordinates.Y);
        if (!world.IsFinite)
            return false;
        point = world;
        return true;
    }

    /// <summary>Creates the original regions and eight exact copies moved half the width in directions 45 degrees apart.</summary>
    /// <param name="regions">The oriented planar material with its holes.</param>
    /// <param name="width">The finite positive width used when preparing an erosion.</param>
    /// <returns>The original material followed by the copies, starting at the positive X direction.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The width is nonpositive or nonfinite.</exception>
    public static ImmutableArray<ImmutableArray<PlanarProfileRegion>> CreateErodingCopies(ReadOnlySpan<PlanarProfileRegion> regions, double width)
    {
        if (!(width > 0 && double.IsFinite(width)))
            throw new ArgumentOutOfRangeException(nameof(width));
        var copies = ImmutableArray.CreateBuilder<ImmutableArray<PlanarProfileRegion>>(9);
        copies.Add([.. regions]);
        var step = width * .5;
        for (var i = 0; i < 8; i++)
        {
            var (sin, cos) = Math.SinCos(i * Math.PI / 4);
            var shift = new Vector2d(cos * step, sin * step);
            var copy = ImmutableArray.CreateBuilder<PlanarProfileRegion>(regions.Length);
            foreach (var region in regions)
                copy.Add(new(Shift(region.Outer, shift),
                    region.Holes.IsDefaultOrEmpty ? [] : [.. region.Holes.Select(hole => Shift(hole, shift))]));
            copies.Add(copy.MoveToImmutable());
        }
        return copies.MoveToImmutable();
    }

    private static bool TryGetPlaneNormal(Plane3d plane, out Vector3d normal)
    {
        normal = default;
        return plane.Origin.IsFinite && plane.Normal.TryNormalizeDirection(out normal);
    }

    private static bool InSlab(ReadOnlySpan<Point3d> points, Point3d top, Vector3d normal, double thickness, double slack)
    {
        foreach (var point in points)
        {
            var depth = top.OffsetFrom(point).Dot(normal);
            if (!(depth >= -slack && depth <= thickness + slack))
                return false;
        }
        return true;
    }

    private static bool BehindPlanes(ReadOnlySpan<Point3d> points, Point3d first, Vector3d firstNormal, Point3d second,
        Vector3d secondNormal, double slack)
    {
        foreach (var point in points)
            if (!(point.OffsetFrom(first).Dot(firstNormal) <= slack && point.OffsetFrom(second).Dot(secondNormal) <= slack))
                return false;
        return true;
    }

    private static bool InShell(ReadOnlySpan<Point3d> points, Point3d origin, Vector3d axis, double inner, double outer)
    {
        foreach (var point in points)
        {
            var difference = point.OffsetFrom(origin);
            var radial = difference.Subtract(axis.Scale(difference.Dot(axis)));
            var radius = Math.Sqrt(radial.LengthSquared);
            if (!(radius >= inner && radius <= outer))
                return false;
        }
        return true;
    }

    private static PlanarProfileLoop Shift(PlanarProfileLoop loop, Vector2d shift)
    {
        Point2d Move(Point2d point) => point.Along(shift, 1);
        var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>(loop.Segments.Length);
        foreach (var segment in loop.Segments)
            segments.Add(segment switch
            {
                ProfileLine line => new ProfileLine(Move(line.Start), Move(line.End)),
                ProfileArc arc => arc with { Center = Move(arc.Center) },
                ProfileConic conic => conic with { First = Move(conic.First), Apex = Move(conic.Apex), Last = Move(conic.Last) },
                ProfileBezier bezier => new ProfileBezier([.. bezier.Controls.Select(Move)]),
                _ => throw new NotSupportedException("The profile segment cannot be translated."),
            });
        return new(segments.MoveToImmutable());
    }
}
