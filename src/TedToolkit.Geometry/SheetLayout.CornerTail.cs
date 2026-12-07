// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's developed corner-tail edits and construction history. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An original outer segment contributing to an edited contour segment.</summary>
/// <param name="Segment">The zero-based index in the input outer contour.</param>
/// <param name="IsWhole">True when the output retains the entire original segment.</param>
public readonly record struct SheetCornerTailParent(int Segment, bool IsWhole);

/// <summary>The edited sheet region and the construction history of its outer contour.</summary>
/// <param name="Region">The edited panel boundary and unchanged holes.</param>
/// <param name="OuterParents">The complete source set at each output segment index, or null when unavailable.</param>
public sealed record SheetCornerTailEdit(PlanarProfileRegion Region, ImmutableArray<ImmutableArray<SheetCornerTailParent>?> OuterParents);

/// <summary>A refusal to restore or move a flat flange's corner setback.</summary>
public enum SheetCornerTailRefusal
{
    /// <summary>The contour was accepted.</summary>
    None,
    /// <summary>The supplied shared side has no usable length.</summary>
    NoLength,
    /// <summary>The shared side runs along the bend.</summary>
    AlongBend,
    /// <summary>The old step has multiple matches or too few surrounding edges.</summary>
    AmbiguousTrim,
    /// <summary>The old step no longer agrees with the adjacent segments.</summary>
    ModifiedTrim,
    /// <summary>The segment beyond the old step is curved.</summary>
    CurvedEdgePastTrim,
    /// <summary>The edge beyond the old step is parallel to the shared side.</summary>
    ParallelEdgePastTrim,
    /// <summary>The restored side would end within the original bend length.</summary>
    ShortTrim,
    /// <summary>A changed continuation prevents locating the original longer side.</summary>
    ModifiedSide,
    /// <summary>Multiple sides match the continuation.</summary>
    AmbiguousSide,
    /// <summary>The new step cannot meet the following straight edge.</summary>
    CannotSetBack,
}

public static partial class SheetLayout
{
    /// <summary>Offsets the continuation of a straight flange side past a shared corner.</summary>
    /// <param name="region">The flat panel boundary and holes.</param>
    /// <param name="origin">The base of the straight side.</param>
    /// <param name="direction">The side's unit direction from the base.</param>
    /// <param name="rise">The original length of the full side.</param>
    /// <param name="start">The distance from the base where the setback begins.</param>
    /// <param name="inward">The unit direction into the panel across the side.</param>
    /// <param name="distance">The distance of the setback.</param>
    /// <param name="edited">The region with its contour construction history on success.</param>
    /// <returns>True when the side and its straight neighbour admit the step.</returns>
    public static bool TrySetBackCornerTail(PlanarProfileRegion region, Point2d origin, Vector2d direction, double rise,
        double start, Vector2d inward, double distance, [NotNullWhen(true)] out SheetCornerTailEdit? edited)
    {
        edited = null;
        var segments = region.Outer.Segments;
        var top = origin.Along(direction, rise);
        var tolerance = Math.Max(rise, 1) * 1e-9;
        var index = -1;
        var forward = false;
        for (var i = 0; i < segments.Length; i++)
        {
            if (segments[i] is not ProfileLine line)
                continue;
            forward = line.Start.IsWithinDistanceOf(origin, tolerance) && line.End.IsWithinDistanceOf(top, tolerance);
            if (forward || line.End.IsWithinDistanceOf(origin, tolerance) && line.Start.IsWithinDistanceOf(top, tolerance))
            {
                index = i;
                break;
            }
        }
        if (index < 0)
            return false;
        var next = forward ? (index + 1) % segments.Length : (index + segments.Length - 1) % segments.Length;
        if (segments[next] is not ProfileLine adjacent)
            return false;
        var first = origin.Along(direction, start);
        var second = first.Along(inward, distance);
        var carrier = adjacent.End.OffsetFrom(adjacent.Start);
        var denominator = direction.Cross(carrier);
        if (Math.Abs(denominator) <= 1e-12)
            return false;
        var ahead = adjacent.Start.OffsetFrom(second).Cross(carrier) / denominator;
        Point2d[] points;
        if (ahead > 0)
        {
            points = [origin, first, second, second.Along(direction, ahead)];
        }
        else
        {
            var across = inward.Cross(carrier);
            if (Math.Abs(across) <= 1e-12)
                return false;
            points = [origin, first, first.Along(inward, adjacent.Start.OffsetFrom(first).Cross(carrier) / across)];
        }
        var end = points[^1];
        var remaining = forward ? adjacent.End.OffsetFrom(end) : end.OffsetFrom(adjacent.Start);
        if (!(remaining.Dot(carrier) > 0))
            return false;
        var replacement = new List<PlanarProfileSegment>(segments.Length + points.Length - 2);
        var parents = new List<ImmutableArray<SheetCornerTailParent>?>(replacement.Capacity);
        for (var i = 0; i < segments.Length; i++)
        {
            if (i == index)
            {
                for (var j = 1; j < points.Length; j++)
                {
                    var a = forward ? j - 1 : points.Length - j;
                    var b = forward ? j : points.Length - j - 1;
                    replacement.Add(new ProfileLine(points[a], points[b]));
                    var originalSlot = forward ? j : points.Length - j;
                    parents.Add(originalSlot == 1 || points.Length == 4 && originalSlot == 3
                        ? ImmutableArray.Create(new SheetCornerTailParent(index, false)) : null);
                }
            }
            else if (i == next)
            {
                replacement.Add(forward ? new ProfileLine(end, adjacent.End) : new ProfileLine(adjacent.Start, end));
                parents.Add([new(i, false)]);
            }
            else
            {
                replacement.Add(segments[i]);
                parents.Add([new(i, true)]);
            }
        }
        edited = new(region with { Outer = new([.. replacement]) }, [.. parents]);
        return true;
    }

    /// <summary>Restores an earlier step on a flange side and applies a new setback to that side.</summary>
    /// <param name="region">The panel's flat region, with any previous step still present.</param>
    /// <param name="edge">The endpoints of the shared side in the flat chart.</param>
    /// <param name="anchor">The bend's origin and unit direction.</param>
    /// <param name="bendLength">The bend length along the anchor.</param>
    /// <param name="oldCut">The previous setback distance.</param>
    /// <param name="newCut">The requested setback distance.</param>
    /// <param name="edited">The edited region and outer contour history on success.</param>
    /// <param name="refusal">The reason a matching continuation could not be edited.</param>
    /// <returns>True for a verified step edit or a side without a continuation to set back.</returns>
    public static bool TryRetargetCornerTail(PlanarProfileRegion region, ProfileLine edge, SheetJointAnchor anchor,
        double bendLength, double oldCut, double newCut, [NotNullWhen(true)] out SheetCornerTailEdit? edited,
        out SheetCornerTailRefusal refusal)
    {
        edited = null;
        refusal = SheetCornerTailRefusal.NoLength;
        var anchorDirection = anchor.Direction;
        var closer = Math.Abs(anchorDirection.Cross(edge.Start.OffsetFrom(anchor.Origin))) <=
            Math.Abs(anchorDirection.Cross(edge.End.OffsetFrom(anchor.Origin)));
        var (origin, sharedEnd) = closer ? (edge.Start, edge.End) : (edge.End, edge.Start);
        var sharedSide = sharedEnd.OffsetFrom(origin);
        if (!TryFlatDirection(sharedSide, out var direction))
            return false;
        var along = origin.OffsetFrom(anchor.Origin).Dot(anchorDirection) < bendLength * .5 ? anchorDirection : -anchorDirection;
        refusal = SheetCornerTailRefusal.AlongBend;
        if (!TryFlatDirection(along - direction * along.Dot(direction), out var inward))
            return false;
        var riseAxis = new Vector2d(-along.Y, along.X);
        if (riseAxis.Dot(direction) <= 0)
            riseAxis = -riseAxis;
        var height = double.Hypot(sharedSide.X, sharedSide.Y);
        var oldEnd = sharedEnd.Along(inward, oldCut);
        var tolerance = Math.Max(height, 1) * 1e-9;
        refusal = RestoreTailStep(region, origin, sharedEnd, oldEnd, direction, height, tolerance, oldCut,
            out var current, out var parents);
        if (refusal != SheetCornerTailRefusal.None)
            return false;
        double? reach = null;
        foreach (var segment in current.Outer.Segments.OfType<ProfileLine>())
        {
            Point2d tip;
            if (segment.Start.IsWithinDistanceOf(origin, tolerance))
                tip = segment.End;
            else if (segment.End.IsWithinDistanceOf(origin, tolerance))
                tip = segment.Start;
            else
                continue;
            var side = tip.OffsetFrom(origin);
            var rise = side.Dot(direction);
            if (rise <= height + tolerance || Math.Abs(direction.Cross(side)) > tolerance)
                continue;
            if (reach is not null)
            {
                refusal = SheetCornerTailRefusal.AmbiguousSide;
                return false;
            }
            reach = rise;
        }
        if (reach is null && current.Outer.Segments.Any(segment => ExtendsPast(segment, sharedEnd) || ExtendsPast(segment, oldEnd)))
        {
            refusal = SheetCornerTailRefusal.ModifiedSide;
            return false;
        }
        if (reach is null || Math.Abs(newCut) <= 1e-12)
        {
            edited = new(current, parents);
            return true;
        }
        if (!TrySetBackCornerTail(current, origin, direction, reach.Value, height, inward, newCut, out var setback))
        {
            refusal = SheetCornerTailRefusal.CannotSetBack;
            return false;
        }
        edited = setback with { OuterParents = [.. setback.OuterParents.Select(set => ComposeTailParents(parents, set))] };
        return true;

        bool ExtendsPast(PlanarProfileSegment segment, Point2d tip) =>
            segment.Start.IsWithinDistanceOf(tip, tolerance) && segment.End.OffsetFrom(tip).Dot(riseAxis) > tolerance ||
            segment.End.IsWithinDistanceOf(tip, tolerance) && segment.Start.OffsetFrom(tip).Dot(riseAxis) > tolerance;
    }
}
