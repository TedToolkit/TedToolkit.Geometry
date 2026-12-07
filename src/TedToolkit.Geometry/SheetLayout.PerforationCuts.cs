// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's cut_holes admission rules and radius-class spatial grid. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A flat perforation associated with its owning field and cut policy.</summary>
/// <param name="Circle">The circular outline in the flat sheet.</param>
/// <param name="Field">The field identifier used for inter-field clearance checks.</param>
/// <param name="CutIntoSolid">Whether the field requests a cut in its panel geometry.</param>
public readonly record struct SheetPerforationCutRequest(ProfileCircle Circle, ulong Field, bool CutIntoSolid);

/// <summary>A circular cut to apply to one planar panel.</summary>
/// <param name="Panel">The zero-based index of the panel to cut.</param>
/// <param name="Outline">The two clockwise semicircles representing the hole in flat coordinates.</param>
public readonly record struct SheetPerforationCut(int Panel, PlanarProfileLoop Outline);

/// <summary>The reason a perforation cut could not be planned, with the fields involved when applicable.</summary>
/// <param name="Reason">The reason the plan was refused.</param>
/// <param name="FirstField">The field that reaches a keep-out or the lower identifier of a conflicting pair.</param>
/// <param name="SecondField">The higher identifier of a conflicting pair.</param>
public readonly record struct SheetPerforationCutFailure(SheetPerforationRefusal Reason, ulong? FirstField = null, ulong? SecondField = null);

public static partial class SheetLayout
{
    private const double PerforationCutClearance = 1e-6;

    /// <summary>Determines which circular perforations can be cut in the flat panels of a sheet.</summary>
    /// <param name="planarPanels">Whether each panel, by index, lies on a plane.</param>
    /// <param name="material">The material regions carried by the panels in the flat sheet.</param>
    /// <param name="bends">The regions of bends and tabs in the flat sheet.</param>
    /// <param name="holes">The circular perforations and their field settings.</param>
    /// <param name="keepOut">Regions that accepted cut outlines must clear by the model contact distance.</param>
    /// <param name="cuts">One outline or null per input on success, or an empty array on refusal.</param>
    /// <param name="failure">The input or clearance failure and any fields involved.</param>
    /// <returns>True when all inputs are readable and the planar cuts satisfy the clearance rules.</returns>
    public static bool TryPlanPerforationCuts(ReadOnlySpan<bool> planarPanels, ReadOnlySpan<SheetPerforationMaterial> material,
        ReadOnlySpan<SheetPerforationBendZone> bends, ReadOnlySpan<SheetPerforationCutRequest> holes,
        ReadOnlySpan<PlanarProfileRegion> keepOut, out ImmutableArray<SheetPerforationCut?> cuts,
        out SheetPerforationCutFailure failure)
    {
        cuts = [];
        foreach (var hole in holes)
            if (!IsReadablePerforation(hole.Circle))
            {
                failure = new(SheetPerforationRefusal.Hole);
                return false;
            }
        var zones = ReadPerforationZones(bends);
        var panels = new int[holes.Length];
        Array.Fill(panels, -1);
        var selected = new List<SheetPerforationCutRequest>();
        for (var i = 0; i < holes.Length; i++)
        {
            var hole = holes[i];
            if (!hole.CutIntoSolid)
                continue;
            var location = PlacePerforation(zones, material, hole.Circle);
            if (location.Place != PerforationPlace.Panel || (uint)location.Index >= planarPanels.Length || !planarPanels[location.Index])
                continue;
            var inflated = hole.Circle with { Radius = hole.Circle.Radius + PerforationCutClearance };
            foreach (var exclusion in keepOut)
                if (DiskOverlapsRegion(exclusion, inflated))
                {
                    failure = new(SheetPerforationRefusal.KeepOut, hole.Field);
                    return false;
                }
            panels[i] = location.Index;
            selected.Add(hole);
        }
        if (FindPerforationConflict(selected) is { } conflict)
        {
            failure = conflict;
            return false;
        }
        var planned = ImmutableArray.CreateBuilder<SheetPerforationCut?>(holes.Length);
        for (var i = 0; i < holes.Length; i++)
        {
            var circle = holes[i].Circle;
            planned.Add(panels[i] < 0 ? null : new SheetPerforationCut(panels[i], new([
                new ProfileArc(circle.Center, circle.Radius, Math.Tau, -Math.PI),
                new ProfileArc(circle.Center, circle.Radius, Math.PI, -Math.PI),
            ])));
        }
        failure = default;
        cuts = planned.MoveToImmutable();
        return true;
    }

    private static SheetPerforationCutFailure? FindPerforationConflict(List<SheetPerforationCutRequest> cuts)
    {
        var sizes = new int[cuts.Count];
        var grids = new SortedDictionary<int, PerforationCutGrid>();
        for (var i = 0; i < cuts.Count; i++)
        {
            var radius = cuts[i].Circle.Radius;
            sizes[i] = Math.ILogB(radius);
            if (!grids.TryGetValue(sizes[i], out var grid))
            {
                grid = new();
                grids.Add(sizes[i], grid);
            }
            grid.CellWidth = Math.Max(grid.CellWidth, 2 * radius + PerforationCutClearance);
        }
        for (var i = 0; i < cuts.Count; i++)
        {
            var grid = grids[sizes[i]];
            var key = grid.Key(cuts[i].Circle.Center);
            if (!grid.Cells.TryGetValue(key, out var cell))
            {
                cell = [];
                grid.Cells.Add(key, cell);
            }
            cell.Add(i);
        }
        for (var i = 0; i < cuts.Count; i++)
        {
            var current = cuts[i];
            // A pair is checked only from its narrower class, or once in input order in the same class.
            foreach (var (size, grid) in grids)
            {
                if (size < sizes[i])
                    continue;
                foreach (var candidate in grid.GetNeighbourIndices(current.Circle.Center))
                {
                    var other = cuts[candidate];
                    if ((size > sizes[i] || candidate > i) && current.Field != other.Field &&
                        current.Circle.Center.DistanceTo(other.Circle.Center) <= current.Circle.Radius + other.Circle.Radius + PerforationCutClearance)
                        return new(SheetPerforationRefusal.Meet, Math.Min(current.Field, other.Field), Math.Max(current.Field, other.Field));
                }
            }
        }
        return null;
    }

    private sealed class PerforationCutGrid
    {
        internal double CellWidth { get; set; }
        internal Dictionary<(long X, long Y), List<int>> Cells { get; } = [];

        internal (long X, long Y) Key(Point2d point) =>
            (long.CreateSaturating(Math.Floor(point.X / CellWidth)), long.CreateSaturating(Math.Floor(point.Y / CellWidth)));

        internal IEnumerable<int> GetNeighbourIndices(Point2d point)
        {
            var (x, y) = Key(point);
            for (var dx = x == long.MinValue ? 0 : -1; dx <= (x == long.MaxValue ? 0 : 1); dx++)
                for (var dy = y == long.MinValue ? 0 : -1; dy <= (y == long.MaxValue ? 0 : 1); dy++)
                    if (Cells.TryGetValue((x + dx, y + dy), out var cell))
                        foreach (var index in cell)
                            yield return index;
        }
    }
}
