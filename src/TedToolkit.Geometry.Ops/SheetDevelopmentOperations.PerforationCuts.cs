// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable perforation cut planning. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Determines which portable circular perforations can be cut in the flat panels of a sheet.</summary>
    /// <param name="planarPanels">Whether each panel, by index, lies on a plane.</param>
    /// <param name="material">The material regions carried by the panels in the flat sheet.</param>
    /// <param name="bends">The bend and tab regions in the flat sheet.</param>
    /// <param name="holes">The circles and perforation field settings.</param>
    /// <param name="keepOut">The regions from which to exclude cut geometry.</param>
    /// <param name="cuts">One outline or null per input on success, or an empty array on refusal.</param>
    /// <param name="failure">The input or clearance failure and any fields involved.</param>
    /// <returns>True when all inputs are readable and the planar cuts satisfy the clearance rules.</returns>
    public static bool TryPlanPerforationCuts(ReadOnlySpan<bool> planarPanels, ReadOnlySpan<SheetPerforationMaterialRecord> material,
        ReadOnlySpan<SheetPerforationBendZoneRecord> bends, ReadOnlySpan<SheetPerforationCutRequestRecord> holes,
        ReadOnlySpan<PlanarProfileRegionRecord> keepOut, out ImmutableArray<SheetPerforationCutRecord?> cuts,
        out SheetPerforationCutFailure failure)
    {
        cuts = [];
        var regions = ReadPerforationMaterial(material);
        var zones = ReadPerforationBends(bends);
        var requests = new SheetPerforationCutRequest[holes.Length];
        for (var i = 0; i < requests.Length; i++)
            requests[i] = new(new(ReadFlatPoint(holes[i].Circle.Center), holes[i].Circle.Radius), holes[i].Field, holes[i].CutIntoSolid);
        var exclusions = new PlanarProfileRegion[keepOut.Length];
        for (var i = 0; i < exclusions.Length; i++)
            exclusions[i] = PlanarProfileConverter.ToKernel(keepOut[i]);
        if (!SheetLayout.TryPlanPerforationCuts(planarPanels, regions, zones, requests, exclusions, out var planned, out failure))
            return false;
        cuts = [.. planned.Select(WritePerforationCut)];
        return true;
    }

    private static SheetPerforationMaterial ReadPerforationMaterial(SheetPerforationMaterialRecord material) =>
        new(material.Panel, PlanarProfileConverter.ToKernel(material.Region));

    private static SheetPerforationMaterial[] ReadPerforationMaterial(ReadOnlySpan<SheetPerforationMaterialRecord> material)
    {
        var regions = new SheetPerforationMaterial[material.Length];
        for (var i = 0; i < regions.Length; i++)
            regions[i] = ReadPerforationMaterial(material[i]);
        return regions;
    }

    private static SheetPerforationBendZone[] ReadPerforationBends(ReadOnlySpan<SheetPerforationBendZoneRecord> bends)
    {
        var zones = new SheetPerforationBendZone[bends.Length];
        for (var i = 0; i < zones.Length; i++)
        {
            var bend = bends[i];
            var zone = bend.Zone;
            zones[i] = new(new(zone.Joint, zone.FirstPanel, zone.SecondPanel, PlanarProfileConverter.ToKernel(zone.Region),
                    ReadFlatLine(zone.Near), ReadFlatLine(zone.Far)),
                bend.AngleRadians, bend.Tabs.IsDefaultOrEmpty ? [] : [.. bend.Tabs.Select(ReadPerforationMaterial)]);
        }
        return zones;
    }

    private static SheetPerforationCutRecord? WritePerforationCut(SheetPerforationCut? cut) =>
        cut is { } item ? new(item.Panel, PlanarProfileConverter.ToRecord(item.Outline)) : null;
}
