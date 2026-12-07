// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts overlapping_setbacks, gather_ends, and past_rails in blend/blend_corner/setback.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies the geometry that limits an explicit curved setback.</summary>
public enum CurvedSetbackLimitKind
{
    /// <summary>The request exceeds the available length of an original guide.</summary>
    PastGuide,

    /// <summary>The request reaches the remote cut on a retained round.</summary>
    PastRails,

    /// <summary>A spring curve cannot be kept clear of an edge of its support face.</summary>
    SpringLeaves,

    /// <summary>The removed corner piece contains a boundary edge or fails its boundary clearance check.</summary>
    PieceHoldsEdge,

    /// <summary>The selected station comes before the crossing of the adjacent rails.</summary>
    RailsCross,

    /// <summary>The fill needs a larger setback to satisfy the curvature certificate.</summary>
    ConcaveFill,
}

/// <summary>Describes a distance restriction on an explicit curved setback.</summary>
/// <param name="Kind">The geometry that bounds the setback.</param>
/// <param name="Edge">The limiting guide or face boundary edge, when the restriction concerns an individual edge.</param>
/// <param name="Distance">The lower or upper setback distance in model units, according to <paramref name="Kind"/>.</param>
/// <remarks>Curvature, containment, and clearance at other faces can impose additional limits.</remarks>
public readonly record struct CurvedSetbackLimit(CurvedSetbackLimitKind Kind, BrepEdgeId? Edge, double Distance)
{
    /// <summary>Gets the affected support face for a face boundary limit.</summary>
    public BrepFaceId? Face { get; init; }
}

public static partial class ExactRoundBuilder
{
    private static CurvedSetbackLimit? ReadSetbackGuideLimit(ReadOnlySpan<BrepEdgeRound> selected, SetbackGuide[] guides,
        double[] rooms, double[] stations, double tolerance)
    {
        CurvedSetbackLimit? limit = null;
        for (var i = 0; i < selected.Length; i++)
        {
            var usable = UsableSetbackReach(guides[i].Edge, rooms[i], tolerance);
            if (stations[i] > usable && (limit is null || usable < limit.Value.Distance))
                limit = new(CurvedSetbackLimitKind.PastGuide, selected[i].Edge, usable);
        }
        return limit;
    }

    private static CurvedSetbackLimit? ReadSetbackCrossingLimit(ReadOnlySpan<BrepEdgeRound> selected, SetbackDistances[] distances,
        double[] stations, double tolerance)
    {
        CurvedSetbackLimit? limit = null;
        for (var i = 0; i < selected.Length; i++)
        {
            var minimum = distances[i].Minimum;
            if (stations[i] < minimum - tolerance && (limit is null || minimum > limit.Value.Distance))
                limit = new(CurvedSetbackLimitKind.RailsCross, selected[i].Edge, minimum);
        }
        return limit;
    }

    private static CurvedSetbackLimit? ReadSetbackMiterLimit(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> selected,
        IBrepFaceLabel?[] labels, SetbackFace[] faces, BrepFaceId[] faceIds, double[] stations, double tolerance)
    {
        var circular = Array.FindIndex(labels, label => label is TorusFaceLabel);
        if (circular < 0)
            return null;

        var circularId = selected[circular].Edge;
        for (var straight = 0; straight < selected.Length; straight++)
        {
            var straightId = selected[straight].Edge;
            if (!TryReadMixedSetbackSection(body, corner, straightId, circularId, labels[straight], labels[circular],
                    faces, faceIds, tolerance, out var section))
                continue;

            var top = section.BetweenRounds(0);
            var wall = section.BetweenRounds(1);
            var side = section.AlongWall(1);
            var straightCut = CheckGuide(straightId, stations[straight], top, wall);
            var circularCut = CheckGuide(circularId, stations[circular], top, side);
            return straightCut is { } first && (circularCut is null || first.Distance <= circularCut.Value.Distance)
                ? straightCut : circularCut;
        }
        return null;

        CurvedSetbackLimit? CheckGuide(BrepEdgeId id, double station, Point3d firstEnd, Point3d secondEnd)
        {
            var guide = body.GetEdge(id);
            var start = guide.StartVertex == corner ? guide.Interval.Min : guide.Interval.Max;
            var first = MeasureReach(firstEnd);
            var second = MeasureReach(secondEnd);
            var distance = UsableSetbackReach(guide, Math.Min(first, second), tolerance);
            return station > distance + tolerance ? new(CurvedSetbackLimitKind.PastRails, id, distance) : null;

            double MeasureReach(Point3d end)
            {
                if (body.ClosestPointOnEdge(id, end, tolerance / 1000)?.EdgeParameter is not { } foot || foot == start)
                    return double.PositiveInfinity;
                return BrepCurveGeometry.GetLength(guide with { Interval = new(start, foot) }, tolerance / 1000);
            }
        }
    }

    private static double UsableSetbackReach(BrepEdge edge, double length, double tolerance)
    {
        var margin = edge.Tolerance > 0 ? 1000 * edge.Tolerance : 2 * tolerance;
        return Math.Max(0, length - margin);
    }
}
