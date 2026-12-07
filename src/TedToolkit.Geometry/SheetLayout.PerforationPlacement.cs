// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the placement and reach tests in SolidCore's develop/perforation.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A piece of flat sheet material assigned to its original panel.</summary>
/// <param name="Panel">The zero-based index of the panel that carries the piece.</param>
/// <param name="Region">The panel material in flat sheet coordinates.</param>
public readonly record struct SheetPerforationMaterial(int Panel, PlanarProfileRegion Region);

/// <summary>A flat bend zone and the cut tabs that ride with its connected panels.</summary>
/// <param name="Zone">The developed bend geometry.</param>
/// <param name="AngleRadians">The bend's spatial turn in radians.</param>
/// <param name="Tabs">The flat tab regions and their panel indices.</param>
public readonly record struct SheetPerforationBendZone(DevelopedSheetBend Zone, double AngleRadians,
    ImmutableArray<SheetPerforationMaterial> Tabs = default);

public static partial class SheetLayout
{
    private enum PerforationPlace { NoPanel, Panel, Tab, Bend, TwoBends }

    private readonly record struct PerforationLocation(PerforationPlace Place, int Index = -1);

    private readonly record struct PerforationZone(SheetPerforationBendZone Source, Point2d Start, Vector2d Along,
        Vector2d Across, double SpanStart, double SpanEnd, double Width, double NeutralRadius, Bounds2d? Bounds);

    private static List<PerforationZone> ReadPerforationZones(ReadOnlySpan<SheetPerforationBendZone> bends)
    {
        var zones = new List<PerforationZone>(bends.Length);
        foreach (var bend in bends)
        {
            var near = bend.Zone.Near;
            var far = bend.Zone.Far;
            if (!TryFlatDirection(near.End.OffsetFrom(near.Start), out var along))
                continue;
            var across = new Vector2d(-along.Y, along.X);
            var width = far.Start.OffsetFrom(near.Start).Dot(across);
            if (width < 0)
            {
                across = -across;
                width = -width;
            }
            var neutral = width / Math.Abs(bend.AngleRadians);
            if (!(width > 0 && neutral > 0 && double.IsFinite(neutral)))
                continue;
            var first = Math.Max(0, far.Start.OffsetFrom(near.Start).Dot(along));
            var last = Math.Min(near.End.OffsetFrom(near.Start).Dot(along), far.End.OffsetFrom(near.Start).Dot(along));
            zones.Add(new(bend, near.Start, along, across, first, last, width, neutral,
                TryReadFlatBox(bend.Zone.Region.Outer, out var bounds) ? bounds : null));
        }
        return zones;
    }

    private static PerforationLocation PlacePerforation(List<PerforationZone> zones,
        ReadOnlySpan<SheetPerforationMaterial> material, ProfileCircle hole)
    {
        var location = new PerforationLocation(PerforationPlace.NoPanel);
        for (var i = 0; i < zones.Count; i++)
        {
            var zone = zones[i];
            if (zone.Bounds is { } bounds && DiskClearsBounds(bounds, hole) ||
                !DiskOverlapsRegion(zone.Source.Zone.Region, hole))
                continue;
            if (location.Place != PerforationPlace.NoPanel)
                return new(PerforationPlace.TwoBends);
            location = new(PerforationPlace.Bend, i);
            if (zone.Source.Tabs.IsDefaultOrEmpty)
                continue;
            foreach (var tab in zone.Source.Tabs)
                if (DiskOverlapsRegion(tab.Region, hole))
                {
                    location = new(PerforationPlace.Tab, tab.Panel);
                    break;
                }
        }
        if (location.Place != PerforationPlace.NoPanel)
            return location;
        foreach (var piece in material)
            if (PerforationRegionContains(piece.Region, hole.Center))
                return new(PerforationPlace.Panel, piece.Panel);
        return location;
    }

    private static bool DiskClearsBounds(Bounds2d bounds, ProfileCircle hole) =>
        hole.Center.X + hole.Radius < bounds.Min.X || hole.Center.X - hole.Radius > bounds.Max.X ||
        hole.Center.Y + hole.Radius < bounds.Min.Y || hole.Center.Y - hole.Radius > bounds.Max.Y;

    private static bool DiskOverlapsRegion(PlanarProfileRegion region, ProfileCircle hole)
    {
        if (DiskReachesLoop(region.Outer, hole))
            return true;
        if (!region.Holes.IsDefaultOrEmpty)
            foreach (var inner in region.Holes)
                if (DiskReachesLoop(inner, hole))
                    return true;
        return PerforationRegionContains(region, hole.Center);
    }

    private static bool PerforationRegionContains(PlanarProfileRegion region, Point2d point) =>
        region.Outer.Contains(point) == true && (region.Holes.IsDefaultOrEmpty || !region.Holes.Any(hole => hole.Contains(point) == true));

    private static bool DiskReachesLoop(PlanarProfileLoop loop, ProfileCircle hole)
    {
        foreach (var segment in loop.Segments)
        {
            var distance = segment switch
            {
                ProfileLine line => new CellGridPiece(line.Start, line.End).DistanceTo(hole.Center),
                ProfileArc arc => CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians).DistanceTo(hole.Center),
                _ => DistanceToPerforationCurve(segment, hole.Center),
            };
            if (distance < hole.Radius)
                return true;
        }
        return false;
    }

    private static double DistanceToPerforationCurve(PlanarProfileSegment segment, Point2d center)
    {
        var distance = Math.Min(center.DistanceTo(segment.Start), center.DistanceTo(segment.End));
        try
        {
            var placement = PlanarProfilePlacement.Lift(segment, Frame3d.Identity);
            var hit = placement.Curve.DropPoint(new(center.X, center.Y, 0), interval: placement.Interval).Solution;
            return hit is { } resolved ? Math.Min(distance, resolved.Distance) : distance;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return distance;
        }
    }
}
