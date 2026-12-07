// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's folded perforation placement and integration. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    /// <summary>Measures the material removed by circular perforations after a developed sheet is folded.</summary>
    /// <param name="fold">The spatial panel and bend evaluators produced by folding the sheet.</param>
    /// <param name="material">The material regions assigned to their panels in the flat sheet.</param>
    /// <param name="bends">The curved zones and their cut tabs in the flat sheet.</param>
    /// <param name="holes">The circles in developed coordinates, in the requested output order.</param>
    /// <param name="thickness">The positive finite sheet thickness.</param>
    /// <param name="masses">The removed material properties in world coordinates, or an empty array on refusal.</param>
    /// <param name="refusal">The reason a perforation cannot be placed or measured.</param>
    /// <returns>True when every hole belongs to planar material or the admitted portion of a single bend.</returns>
    public static bool TryMeasureFoldedHoles(SheetFold fold, ReadOnlySpan<SheetPerforationMaterial> material,
        ReadOnlySpan<SheetPerforationBendZone> bends, ReadOnlySpan<ProfileCircle> holes, double thickness,
        out ImmutableArray<SheetHoleMass> masses, out SheetPerforationRefusal refusal)
    {
        masses = [];
        refusal = ValidatePerforations(holes, thickness);
        if (refusal != SheetPerforationRefusal.None)
            return false;
        var resolved = new SheetPerforationBendZone[bends.Length];
        for (var i = 0; i < bends.Length; i++)
        {
            var bend = bends[i];
            var folded = GetPerforationBend(fold, bend.Zone.Joint);
            resolved[i] = folded is null ? bend : bend with { AngleRadians = folded.AngleRadians };
        }
        var zones = ReadPerforationZones(resolved);
        var measured = ImmutableArray.CreateBuilder<SheetHoleMass>(holes.Length);
        foreach (var hole in holes)
        {
            var location = PlacePerforation(zones, material, hole);
            refusal = TryMeasureFoldedHole(fold, zones, location, hole, thickness, out var mass);
            if (refusal != SheetPerforationRefusal.None)
                return false;
            measured.Add(mass);
        }
        masses = measured.MoveToImmutable();
        return true;
    }

    private static SheetPerforationRefusal TryMeasureFoldedHole(SheetFold fold, List<PerforationZone> zones,
        PerforationLocation location, ProfileCircle hole, double thickness, out SheetHoleMass mass)
    {
        mass = default;
        switch (location.Place)
        {
            case PerforationPlace.Panel:
            case PerforationPlace.Tab:
                if (!IsPlanarPerforationPanel(fold, location.Index))
                    return SheetPerforationRefusal.OnRoll;
                var at = fold.GetFlatPlacement(location.Index).Inverse().Transform(hole.Center);
                mass = MeasureCylindricalHole(fold.PanelFrames[location.Index], hole with { Center = at }, thickness);
                return SheetPerforationRefusal.None;
            case PerforationPlace.Bend:
                return IntegratePerforationBend(fold, zones[location.Index], hole, thickness, out mass);
            case PerforationPlace.TwoBends:
                return SheetPerforationRefusal.TwoBends;
            default:
                return SheetPerforationRefusal.NoPanel;
        }
    }

    private static SheetPerforationRefusal IntegratePerforationBend(SheetFold fold, PerforationZone zone, ProfileCircle hole,
        double thickness, out SheetHoleMass mass)
    {
        mass = default;
        var center = hole.Center.OffsetFrom(zone.Start);
        var along = center.Dot(zone.Along);
        if (!(along - hole.Radius >= zone.SpanStart && along + hole.Radius <= zone.SpanEnd))
            return SheetPerforationRefusal.AcrossBendEnd;
        var (first, second) = (zone.Source.Zone.FirstPanel, zone.Source.Zone.SecondPanel);
        if (!IsPlanarPerforationPanel(fold, first) || !IsPlanarPerforationPanel(fold, second))
            return SheetPerforationRefusal.OnRoll;
        if (GetPerforationBend(fold, zone.Source.Zone.Joint) is not { } bend)
            return SheetPerforationRefusal.Unreadable;

        var cross = center.Dot(zone.Across);
        var lowest = cross - hole.Radius;
        var highest = cross + hole.Radius;
        var across = new PerforationPart(default, default, bend, bend.Axis, zone.NeutralRadius);
        var near = new PerforationPart(fold.PanelFrames[first], fold.GetFlatPlacement(first).Inverse());
        var far = new PerforationPart(fold.PanelFrames[second], fold.GetFlatPlacement(second).Inverse());
        try
        {
            var middlePart = cross <= 0 ? near : cross <= zone.Width ? across : far;
            var middle = middlePart.Map(hole.Center, thickness / 2).Point;
            var sum = new PerforationMoments();
            sum.AddPart(near, zone, hole, cross, thickness, lowest, Math.Min(0, highest), middle);
            sum.AddPart(across, zone, hole, cross, thickness, Math.Max(0, lowest), Math.Min(zone.Width, highest), middle);
            sum.AddPart(far, zone, hole, cross, thickness, Math.Max(zone.Width, lowest), highest, middle);
            return sum.TryMeasure(middle, out mass) ? SheetPerforationRefusal.None : SheetPerforationRefusal.NoVolume;
        }
        catch (ArithmeticException)
        {
            return SheetPerforationRefusal.Unreadable;
        }
    }

    private static FoldedSheetBend? GetPerforationBend(SheetFold fold, int joint) =>
        (uint)joint < fold.Bends.Length ? fold.Bends[joint] : null;

    private static bool IsPlanarPerforationPanel(SheetFold fold, int panel) =>
        (uint)panel < fold.PanelFrames.Length && fold.GetPanelSurface(panel) is SheetPanelSurface.Plane;

    private readonly record struct PerforationPart(Frame3d Frame, RigidTransform2d Inverse,
        FoldedSheetBend? Bend = null, Line3d Axis = default, double NeutralRadius = 0)
    {
        internal (Point3d Point, double Stretch) Map(Point2d position, double depth)
        {
            if (Bend is null)
            {
                var local = Inverse.Transform(position);
                return (Frame.ToWorld(new Point3d(local.X, local.Y, depth)), 1);
            }
            var curved = Bend.Evaluate(position, depth);
            return (curved, curved.OffsetFrom(Axis.Origin).Cross(Axis.Direction).Length / NeutralRadius);
        }
    }
}
