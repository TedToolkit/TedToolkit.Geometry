// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts step restoration and parent composition in SolidCore's develop/corner_tail.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    private static SheetCornerTailRefusal RestoreTailStep(PlanarProfileRegion region, Point2d origin, Point2d sharedEnd,
        Point2d oldEnd, Vector2d direction, double height, double tolerance, double oldCut, out PlanarProfileRegion restored,
        out ImmutableArray<ImmutableArray<SheetCornerTailParent>?> parents)
    {
        var outer = region.Outer.Segments;
        restored = region;
        parents = [.. Enumerable.Range(0, outer.Length).Select(index =>
            (ImmutableArray<SheetCornerTailParent>?)ImmutableArray.Create(new SheetCornerTailParent(index, true)))];
        if (Math.Abs(oldCut) <= 1e-12)
            return SheetCornerTailRefusal.None;
        var step = -1;
        var forward = false;
        for (var i = 0; i < outer.Length; i++)
        {
            if (outer[i] is not ProfileLine line)
                continue;
            var matches = Same(line.Start, sharedEnd) && Same(line.End, oldEnd);
            if (!matches && !(Same(line.Start, oldEnd) && Same(line.End, sharedEnd)))
                continue;
            if (step >= 0 || outer.Length < 4)
                return SheetCornerTailRefusal.AmbiguousTrim;
            step = i;
            forward = matches;
        }
        if (step < 0)
            return SheetCornerTailRefusal.None;
        var count = outer.Length;
        var first = (step + count - 1) % count;
        var order = Enumerable.Range(0, count).Select(i => (first + i) % count).ToArray();
        var segments = order.Select(i => outer[i]).ToArray();
        if (segments[0] is not ProfileLine before || segments[2] is not ProfileLine after)
            return SheetCornerTailRefusal.ModifiedTrim;
        var top = forward ? after.End : before.Start;
        var connected = forward
            ? Same(before.Start, origin) && Same(before.End, sharedEnd) && Same(after.Start, oldEnd)
            : Same(before.End, oldEnd) && Same(after.Start, sharedEnd) && Same(after.End, origin);
        var past = forward ? 3 : count - 1;
        if (segments[past] is not ProfileLine continued)
            return SheetCornerTailRefusal.CurvedEdgePastTrim;
        var reach = top.OffsetFrom(oldEnd);
        if (!connected || !Same(forward ? continued.Start : continued.End, top) ||
            Math.Abs(direction.Cross(reach)) > tolerance || reach.Dot(direction) <= tolerance)
            return SheetCornerTailRefusal.ModifiedTrim;
        var carrier = continued.End.OffsetFrom(continued.Start);
        var cross = direction.Cross(carrier);
        if (Math.Abs(cross) <= 1e-12)
            return SheetCornerTailRefusal.ParallelEdgePastTrim;
        var originalTop = origin.Along(direction, continued.Start.OffsetFrom(origin).Cross(carrier) / cross);
        if (originalTop.OffsetFrom(origin).Dot(direction) <= height + tolerance)
            return SheetCornerTailRefusal.ShortTrim;
        segments[past] = forward ? new ProfileLine(originalTop, continued.End) : new ProfileLine(continued.Start, originalTop);
        PlanarProfileSegment original = forward ? new ProfileLine(origin, originalTop) : new ProfileLine(originalTop, origin);
        restored = region with { Outer = new([original, .. segments.AsSpan(3)]) };
        ImmutableArray<SheetCornerTailParent> consumed = [new(order[0], forward), new(order[1], false), new(order[2], !forward)];
        parents = [consumed, .. order.Skip(3).Select((id, index) =>
            (ImmutableArray<SheetCornerTailParent>?)ImmutableArray.Create(new SheetCornerTailParent(id, index + 3 != past)))];
        return SheetCornerTailRefusal.None;

        bool Same(Point2d a, Point2d b) => a.IsWithinDistanceOf(b, tolerance);
    }

    private static ImmutableArray<SheetCornerTailParent>? ComposeTailParents(
        ImmutableArray<ImmutableArray<SheetCornerTailParent>?> original, ImmutableArray<SheetCornerTailParent>? fragments)
    {
        if (fragments is not { } parents)
            return null;
        var result = ImmutableArray.CreateBuilder<SheetCornerTailParent>(3);
        foreach (var parent in parents)
        {
            if (original[parent.Segment] is not { } upstream)
                return null;
            foreach (var source in upstream)
            {
                var item = source with { IsWhole = source.IsWhole && parent.IsWhole };
                var index = 0;
                while (index < result.Count && result[index].Segment != item.Segment)
                    index++;
                if (index < result.Count)
                    result[index] = item with { IsWhole = result[index].IsWhole && item.IsWhole };
                else if (result.Count == 3)
                    return null;
                else
                    result.Add(item);
            }
        }
        return result.ToImmutable();
    }
}
