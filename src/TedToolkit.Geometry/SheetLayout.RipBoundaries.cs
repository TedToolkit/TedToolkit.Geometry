// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cut_by_rips, stretches_along, portion and join in solidcore/src/develop/layout.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    private const double OutlineTolerance = 1e-6;
    private const double RipMiddleTolerance = 1e-3;

    private readonly record struct RipRange(double Start, double End, int Joint, ImmutableArray<PlanarProfileSegment> Cut);
    private readonly record struct RipEdge(PlanarProfileSegment Segment, int Source, int? Joint);

    private readonly record struct StraightRip(Point2d Start, Vector2d Way, double Length, ProfileLine Cut)
    {
        internal bool Contains(Point2d point) => Math.Abs(point.OffsetFrom(Start).Cross(Way)) <= OutlineTolerance;
        internal double Along(Point2d point) => point.OffsetFrom(Start).Dot(Way);
    }

    private static DevelopedSheetPanel CutRips(DevelopedSheetPanel flat, List<RipSide> sides, CancellationToken cancellationToken)
    {
        PlanarProfileLoop[] loops = [flat.Region.Outer, .. flat.Region.Holes];
        var ranges = new List<RipRange>[loops.Length];
        for (var i = 0; i < ranges.Length; i++)
            ranges[i] = [];
        foreach (var side in sides)
        {
            cancellationToken.ThrowIfCancellationRequested();
            FindRipRanges(loops, ranges, side, cancellationToken);
        }

        var reach = flat.Region.Outer.Segments.Sum(RipEdgeLength) + 1;
        var authored = flat.SourceSegments.ToBuilder();
        var joints = ImmutableArray.CreateBuilder<ImmutableArray<int?>>(loops.Length);
        for (var i = 0; i < loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ranges[i].Count == 0)
            {
                joints.Add([.. Enumerable.Repeat<int?>(null, loops[i].Segments.Length)]);
                continue;
            }
            var edges = ReplaceRipRanges(loops[i].Segments, authored[i], ranges[i], reach, cancellationToken);
            loops[i] = new([.. edges.Select(edge => edge.Segment)]);
            authored[i] = [.. edges.Select(edge => edge.Source)];
            joints.Add([.. edges.Select(edge => edge.Joint)]);
        }
        return new(new(loops[0], [.. loops.Skip(1)]), authored.ToImmutable())
        {
            RipJoints = joints.MoveToImmutable(),
        };
    }

    private static void FindRipRanges(PlanarProfileLoop[] loops, List<RipRange>[] ranges, RipSide side, CancellationToken cancellationToken)
    {
        var chord = side.End.OffsetFrom(side.Start);
        StraightRip? straight = side.Cut is [ProfileLine line] && RigidTransform2d.TryNormalize(chord, out var way) &&
            Math.Abs(side.Middle.OffsetFrom(side.Start).Cross(way)) <= OutlineTolerance
            ? new(side.Start, way, chord.Length, line) : null;
        for (var i = 0; i < loops.Length; i++)
        {
            var segments = loops[i].Segments;
            if (FindOutlinePosition(segments, side.Start, OutlineTolerance, cancellationToken) is not { } start ||
                FindOutlinePosition(segments, side.End, OutlineTolerance, cancellationToken) is not { } end ||
                FindOutlinePosition(segments, side.Middle, RipMiddleTolerance, cancellationToken) is not { } middle)
                continue;
            var forward = Wrap(end - start, segments.Length);
            if (forward > 0 && Wrap(middle - start, segments.Length) > forward)
                throw new SheetRipException(side.Joint, SheetRipFailure.AgainstOutline);
            if (straight is not { } s ||
                ReadLoopPortion(segments, start, end).All(p => p.Segment is ProfileLine && s.Contains(p.Segment.Start) && s.Contains(p.Segment.End)))
            {
                ranges[i].Add(new(start, end, side.Joint, side.Cut));
                return;
            }
            // A notch may interrupt a straight edge. Recover each remaining collinear stretch.
            break;
        }
        if (straight is not { } rest)
            throw new SheetRipException(side.Joint, SheetRipFailure.OffOutline);
        var found = false;
        for (var i = 0; i < loops.Length; i++)
        {
            foreach (var (start, end, low, high) in FindStraightStretches(loops[i].Segments, rest, cancellationToken))
            {
                var moved = new ProfileLine(rest.Cut.Evaluate(low / rest.Length), rest.Cut.Evaluate(high / rest.Length));
                ranges[i].Add(new(start, end, side.Joint, [moved]));
                found = true;
            }
        }
        if (!found)
            throw new SheetRipException(side.Joint, SheetRipFailure.OffOutline);
    }

    private static List<(double Start, double End, double Low, double High)> FindStraightStretches(
        ImmutableArray<PlanarProfileSegment> segments, StraightRip line, CancellationToken cancellationToken)
    {
        var runs = new List<(double Start, double End, double Low, double High)>();
        for (var i = 0; i < segments.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (segments[i] is not ProfileLine edge || !line.Contains(edge.Start) || !line.Contains(edge.End))
                continue;
            var a = line.Along(edge.Start);
            var b = line.Along(edge.End);
            var low = Math.Max(a, 0);
            var high = Math.Min(b, line.Length);
            if (high - low <= OutlineTolerance)
                continue;
            var start = i + (low - a) / (b - a);
            var end = i + (high - a) / (b - a);
            if (runs.Count > 0 && runs[^1].End == start)
                runs[^1] = (runs[^1].Start, end, runs[^1].Low, high);
            else
                runs.Add((start, end, low, high));
        }
        return runs;
    }

    private static double? FindOutlinePosition(ImmutableArray<PlanarProfileSegment> segments, Point2d point, double tolerance,
        CancellationToken cancellationToken)
    {
        double? found = null;
        var best = double.PositiveInfinity;
        for (var i = 0; i < segments.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var segment = segments[i];
            var parameter = ClosestRipParameter(segment, point);
            var distance = segment.Evaluate(parameter).DistanceTo(point);
            if (distance <= tolerance && distance < best)
            {
                best = distance;
                found = i + parameter;
            }
        }
        return found;
    }

    private static List<RipEdge> ReplaceRipRanges(ImmutableArray<PlanarProfileSegment> segments, ImmutableArray<int> authored,
        List<RipRange> ranges, double reach, CancellationToken cancellationToken)
    {
        var ordered = ranges.OrderBy(range => range.Start).ToArray();
        var stretches = new List<List<RipEdge>>();
        for (var i = 0; i < ordered.Length; i++)
        {
            var range = ordered[i];
            if (!range.Cut.IsEmpty)
                stretches.Add([.. range.Cut.Select(cut => new RipEdge(cut, -1, range.Joint))]);
            var next = ordered[(i + 1) % ordered.Length];
            var kept = ReadLoopPortion(segments, range.End, next.Start).Select(p => new RipEdge(p.Segment, authored[p.Index], null)).ToList();
            if (kept.Count > 0)
                stretches.Add(kept);
        }
        for (var i = 0; i < stretches.Count && stretches.Count > 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            JoinRipStretches(stretches[i], stretches[(i + 1) % stretches.Count], reach, stretches.Count == 2, cancellationToken);
        }

        const double hair = 10 * RipTolerance;
        var edges = stretches.SelectMany(stretch => stretch).Where(edge => RipEdgeLength(edge.Segment) > hair).ToList();
        for (var i = 0; i < edges.Count; i++)
        {
            var end = edges[i].Segment.End;
            var next = (i + 1) % edges.Count;
            if (edges[next].Segment is ProfileLine line && line.Start.DistanceTo(end) <= hair)
                edges[next] = edges[next] with { Segment = new ProfileLine(end, line.End) };
        }
        edges.RemoveAll(edge => RipEdgeLength(edge.Segment) <= hair);
        return edges;
    }

    private static IEnumerable<(PlanarProfileSegment Segment, int Index)> ReadLoopPortion(
        ImmutableArray<PlanarProfileSegment> segments, double start, double end)
    {
        var count = segments.Length;
        start = Wrap(Snap(start), count);
        end = Wrap(Snap(end), count);
        if (Math.Abs(end - start) < RipTolerance)
            yield break;
        if (end < start)
            end += count;
        while (end - start > RipTolerance)
        {
            var floor = (int)Math.Floor(start);
            var until = Math.Min(floor + 1d, end);
            var index = floor % count;
            var part = RipPart(segments[index], start - floor, until - floor);
            if (RipEdgeLength(part) > 0)
                yield return (part, index);
            start = until;
        }

        static double Snap(double x) => Math.Abs(x - Math.Round(x)) < RipTolerance ? Math.Round(x) : x;
    }

    private static double Wrap(double value, int count)
    {
        var remainder = value % count;
        return remainder < 0 ? remainder + count : remainder;
    }

    private static void JoinRipStretches(List<RipEdge> first, List<RipEdge> second, double reach, bool twice,
        CancellationToken cancellationToken)
    {
        if (first.Count == 0 || second.Count == 0)
            return;
        var last = first[^1];
        var next = second[0];
        var a = last.Segment.End;
        var b = next.Segment.Start;
        var distance = a.DistanceTo(b);
        if (distance <= OutlineTolerance)
            return;

        var farA = first[0].Segment.Start;
        var farB = second[^1].Segment.End;
        if (Nearest(RipMeetings(first, second, cancellationToken), 50, twice) is { } cross)
        {
            TrimEnd(first, cross.First, cross.FirstParameter);
            TrimStart(second, cross.Second, cross.SecondParameter);
            return;
        }

        var made = last.Joint ?? next.Joint;
        if (!TryRipEndDirection(last.Segment, atEnd: true, out var ta) ||
            !TryRipEndDirection(next.Segment, atEnd: false, out var tb))
        {
            AppendBridge(a, b, made);
            return;
        }
        var forward = new ProfileLine(a, a.Along(ta, reach));
        if (Nearest(RipMeetings(forward, next.Segment), 4) is { } firstMeet)
        {
            AppendBridge(a, firstMeet.Point, made);
            TrimStart(second, 0, firstMeet.SecondParameter);
            return;
        }
        var backward = new ProfileLine(b.Along(tb, -reach), b);
        var madeSecond = next.Joint ?? last.Joint;
        if (Nearest(RipMeetings(last.Segment, backward), 4) is { } secondMeet)
        {
            TrimEnd(first, first.Count - 1, secondMeet.FirstParameter);
            second.Insert(0, new(new ProfileLine(secondMeet.Point, b), -1, madeSecond));
            return;
        }

        var determinant = ta.Cross(tb);
        if (Math.Abs(determinant) > 1e-12)
        {
            var delta = b.OffsetFrom(a);
            var advance = delta.Cross(tb) / determinant;
            var retreat = delta.Cross(ta) / determinant;
            if (advance > 0 && retreat > 0 && advance <= 4 * distance && retreat <= 4 * distance)
            {
                var point = a.Along(ta, advance);
                AppendBridge(a, point, made);
                second.Insert(0, new(new ProfileLine(point, b), -1, madeSecond));
                return;
            }
        }
        AppendBridge(a, b, made);

        void AppendBridge(Point2d start, Point2d end, int? joint) => first.Add(new(new ProfileLine(start, end), -1, joint));

        RipMeeting? Nearest(IEnumerable<RipMeeting> meetings, double limit, bool compareFar = false)
        {
            RipMeeting? best = null;
            var score = double.PositiveInfinity;
            foreach (var meeting in meetings)
            {
                var towardA = meeting.Point.DistanceTo(a);
                var towardB = meeting.Point.DistanceTo(b);
                if (towardA > limit * distance || towardB > limit * distance)
                    continue;
                var awayA = meeting.Point.DistanceTo(farA);
                var awayB = meeting.Point.DistanceTo(farB);
                if (awayA <= OutlineTolerance || awayB <= OutlineTolerance ||
                    compareFar && towardA + towardB > awayA + awayB || towardA + towardB >= score)
                    continue;
                best = meeting;
                score = towardA + towardB;
            }
            return best;
        }
    }

    private static void TrimEnd(List<RipEdge> stretch, int index, double parameter)
    {
        stretch.RemoveRange(index + 1, stretch.Count - index - 1);
        var tail = stretch[^1];
        var part = RipPart(tail.Segment, 0, parameter);
        if (RipEdgeLength(part) > RipTolerance)
            stretch[^1] = tail with { Segment = part };
        else
            stretch.RemoveAt(index);
    }

    private static void TrimStart(List<RipEdge> stretch, int index, double parameter)
    {
        stretch.RemoveRange(0, index);
        var head = stretch[0];
        var part = RipPart(head.Segment, parameter, 1);
        if (RipEdgeLength(part) > RipTolerance)
            stretch[0] = head with { Segment = part };
        else
            stretch.RemoveAt(0);
    }
}
