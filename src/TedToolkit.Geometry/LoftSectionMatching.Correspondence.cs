// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts correspondence events and carried cuts in solidcore/src/sweep/loft_sections.rs.

namespace TedToolkit.Geometry;

public static partial class LoftSectionMatching
{
    private readonly record struct LoftPlace(int Index, double Parameter = -1)
    {
        internal bool IsVertex => Parameter < 0;
    }

    private readonly record struct LoftEvent(LoftPlace A, LoftPlace B);

    private sealed record SectionCuts(double[][] A, bool[][] AFeatures, double[][] B, bool[][] BFeatures, int BStart);

    private static bool MatchNoncircularLoftSections(WoundLoftSection[] sections, int maxSegments, bool matchRuns, out int leader,
        CancellationToken cancellationToken)
    {
        var outlined = Enumerable.Range(0, sections.Length).Where(i => sections[i].Circle is null).ToArray();
        foreach (var i in outlined)
        {
            cancellationToken.ThrowIfCancellationRequested();
            sections[i] = sections[i] with { Pieces = RemoveStationaryLoftPieces(sections[i].Pieces) };
        }
        var origin = matchRuns ? Array.FindIndex(outlined, i => sections[i].Pieces.Any(piece => piece.IsFeature)) : 0;
        origin = Math.Max(0, origin);
        leader = outlined[origin];
        var order = Enumerable.Range(origin, outlined.Length - origin).Concat(Enumerable.Range(0, origin).Reverse());
        var matched = new List<int>();
        foreach (var position in order)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var i = outlined[position];
            var section = sections[i];
            var neighbour = position == origin ? -1 : outlined[position + (position > origin ? -1 : 1)];
            var pieces = matchRuns
                ? StartAtLoftFeature(section, neighbour >= 0 ? sections[neighbour] : null, cancellationToken)
                : section.Pieces;
            if (neighbour >= 0)
            {
                var prior = sections[neighbour];
                var grid = new LoftGrid(new(prior.Pieces, prior.Pairing), new(pieces, section.Pairing));
                var walk = FindLoftWalk(grid, anchored: true, cancellationToken);
                if (walk is null)
                    return false;
                var cuts = LoftCuts(grid, walk);
                var matchedCount = pieces.Length + cuts.B.Sum(items => items.Length);
                if (matchedCount > Math.Min(maxSegments, PlanarProfileLoop.MaximumSegmentCount))
                    return false;
                foreach (var index in matched)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var earlier = sections[index];
                    var carried = index == neighbour ? cuts.A : CarryLoftCuts(grid.A.Segments, earlier.Pieces, cuts.A);
                    sections[index] = earlier with { Pieces = CutLoftTrace(earlier.Pieces, carried, cuts.AFeatures) };
                    if (sections[index].Pieces.Length != matchedCount)
                        throw NoLoftCorrespondence();
                }
                pieces = RotateLoftTrace(CutLoftTrace(pieces, cuts.B, cuts.BFeatures), cuts.BStart);
            }
            if (pieces.Length > maxSegments)
                return false;
            sections[i] = section with { Pieces = pieces };
            matched.Add(i);
        }
        return true;
    }

    private static SectionCuts LoftCuts(LoftGrid grid, LoftWalk walk)
    {
        var events = new List<LoftEvent>();
        int m = grid.A.Count, n = grid.B.Count;
        var (i, j) = (0, walk.Start);
        foreach (var step in walk.Steps)
        {
            switch (step)
            {
                case LoftStep.Pair:
                    events.Add(new(new(i++), new(j++ % n)));
                    break;
                case LoftStep.OnlyA:
                    var b = (j + n - 1) % n;
                    events.Add(new(new(i), new(b, grid.B.Land(b, grid.A.Points[i]).Parameter)));
                    i++;
                    break;
                case LoftStep.OnlyB:
                    var a = (i + m - 1) % m;
                    events.Add(new(new(a, grid.A.Land(a, grid.B.Points[j % n]).Parameter), new(j % n)));
                    j++;
                    break;
            }
        }
        RotateEvents(events);
        var pairs = Enumerable.Range(0, events.Count).Where(k => events[k].A.IsVertex && events[k].B.IsVertex).ToArray();
        if (pairs.Length > 0)
        {
            events = PlaceByShares(grid, events, pairs);
            RotateEvents(events);
        }
        KeepCutsInOrder(events, grid, pairs.Length > 0);

        var aMarked = NewCutLists(m);
        var bMarked = NewCutLists(n);
        foreach (var (a, b) in events)
        {
            if (!a.IsVertex)
                aMarked[a.Index].Add((a.Parameter, grid.B.Features[b.Index]));
            if (!b.IsVertex)
                bMarked[b.Index].Add((b.Parameter, grid.A.Features[a.Index]));
        }
        var (cutsA, featuresA) = ReadMarkedLoftCuts(aMarked);
        var (cutsB, featuresB) = ReadMarkedLoftCuts(bMarked);
        var start = events[0].B;
        var bStart = start.Index + cutsB.Take(start.Index).Sum(cuts => cuts.Length);
        if (!start.IsVertex)
            bStart += 1 + cutsB[start.Index].Count(cut => cut < start.Parameter);
        return new(cutsA, featuresA, cutsB, featuresB, bStart);

        static List<(double Parameter, bool Feature)>[] NewCutLists(int count)
        {
            var cuts = new List<(double Parameter, bool Feature)>[count];
            for (var k = 0; k < count; k++)
                cuts[k] = [];
            return cuts;
        }
    }

    private static (double[][] Cuts, bool[][] Features) ReadMarkedLoftCuts(List<(double Parameter, bool Feature)>[] marked)
    {
        var cuts = new double[marked.Length][];
        var features = new bool[marked.Length][];
        for (var i = 0; i < marked.Length; i++)
        {
            var list = marked[i];
            list.Sort(static (a, b) => a.Parameter.CompareTo(b.Parameter));
            var ordered = cuts[i] = list.Select(cut => cut.Parameter).ToArray();
            var flags = features[i] = list.Select(cut => cut.Feature).ToArray();
            for (var first = 0; first < ordered.Length;)
            {
                if (flags[first])
                {
                    first++;
                    continue;
                }
                var end = first + 1;
                while (end < ordered.Length && !flags[end])
                    end++;
                var lower = first > 0 ? ordered[first - 1] : 0;
                var upper = end < ordered.Length ? ordered[end] : 1;
                for (var k = first; k < end; k++)
                    ordered[k] = double.Lerp(lower, upper, (double)(k - first + 1) / (end - first + 1));
                first = end;
            }
            if (!ValidLoftCuts(ordered))
                throw NoLoftCorrespondence();
        }
        return (cuts, features);
    }

    private static void RotateEvents(List<LoftEvent> events)
    {
        var index = events.FindIndex(e => e.A.IsVertex && e.A.Index == 0);
        if (index < 0)
            throw NoLoftCorrespondence();
        if (index == 0)
            return;
        var prefix = events.GetRange(0, index);
        events.RemoveRange(0, index);
        events.AddRange(prefix);
    }

    private static List<LoftEvent> PlaceByShares(LoftGrid grid, List<LoftEvent> events, int[] pairs)
    {
        var result = new List<LoftEvent>(events.Count);
        for (var k = 0; k < pairs.Length; k++)
        {
            var start = events[pairs[k]];
            var end = events[pairs[(k + 1) % pairs.Length]];
            result.Add(start);
            var (lengthA, a) = RunShares(grid.A, start.A.Index, end.A.Index);
            var (lengthB, b) = RunShares(grid.B, start.B.Index, end.B.Index);
            var onA = new LoftCursor(grid.A, start.A.Index, end.A.Index);
            var onB = new LoftCursor(grid.B, start.B.Index, end.B.Index);
            var (i, j) = (0, 0);
            while (i < a.Count || j < b.Count)
            {
                var nextA = i < a.Count ? a[i] : (0, double.PositiveInfinity);
                var nextB = j < b.Count ? b[j] : (0, double.PositiveInfinity);
                var gap = Math.Abs(nextA.Item2 - nextB.Item2);
                if (gap <= CircleAngleTolerance || gap * Math.Min(lengthA, lengthB) < LoftMinimumEdge)
                {
                    result.Add(new(new(nextA.Item1), new(nextB.Item1)));
                    i++;
                    j++;
                }
                else if (nextA.Item2 < nextB.Item2)
                {
                    result.Add(new(new(nextA.Item1), onB.At(nextA.Item2 * lengthB)));
                    i++;
                }
                else
                {
                    result.Add(new(onA.At(nextB.Item2 * lengthA), new(nextB.Item1)));
                    j++;
                }
            }
        }
        return result;
    }

    private static (double Total, List<(int Vertex, double Share)> Before) RunShares(LoftSide side, int start, int end)
    {
        var vertices = new List<(int, double)>();
        var length = 0d;
        var at = start;
        do
        {
            length += side.Segments[at].Length;
            at = (at + 1) % side.Count;
            if (at != end)
                vertices.Add((at, length));
        } while (at != end);
        for (var i = 0; i < vertices.Count; i++)
        {
            var (vertex, position) = vertices[i];
            vertices[i] = (vertex, position / length);
        }
        return (length, vertices);
    }

    private sealed class LoftCursor(LoftSide side, int first, int end)
    {
        private int _edge = first;
        private double _before;

        internal LoftPlace At(double distance)
        {
            while (true)
            {
                var segment = side.Segments[_edge];
                var next = (_edge + 1) % side.Count;
                if (distance < _before + segment.Length || next == end)
                    return new(_edge, Math.Clamp(segment.ParameterAtLength(distance - _before), 1e-9, 1 - 1e-9));
                _before += segment.Length;
                _edge = next;
            }
        }
    }

    private static void KeepCutsInOrder(List<LoftEvent> events, LoftGrid grid, bool hasPairs)
    {
        Arrange(grid.A, false, 0);
        Arrange(grid.B, true, events.TakeWhile(e => !e.B.IsVertex).Count());

        void Arrange(LoftSide side, bool second, int from)
        {
            var runs = new Dictionary<int, List<int>>();
            for (var i = 0; i < events.Count; i++)
            {
                var index = (from + i) % events.Count;
                var place = second ? events[index].B : events[index].A;
                if (place.IsVertex)
                    continue;
                if (!runs.TryGetValue(place.Index, out var run))
                {
                    run = [];
                    runs.Add(place.Index, run);
                }
                run.Add(index);
            }
            foreach (var (segment, run) in runs)
            {
                var t = run.Select(index => (second ? events[index].B : events[index].A).Parameter).ToArray();
                var placed = hasPairs ? SpaceLoftCuts(side.Segments[segment], t) : IncreaseLoftCuts(t);
                for (var i = 0; i < run.Count; i++)
                {
                    var index = run[i];
                    var value = new LoftPlace(segment, placed[i]);
                    events[index] = second ? events[index] with { B = value } : events[index] with { A = value };
                }
            }
        }
    }

    private static bool ValidLoftCuts(IReadOnlyList<double> cuts)
    {
        var last = 0d;
        foreach (var cut in cuts)
        {
            if (!(cut > last && cut < 1))
                return false;
            last = cut;
        }
        return true;
    }

    private static double[] IncreaseLoftCuts(double[] cuts)
    {
        var count = cuts.Length;
        var gap = Math.Min(.001, .5 / (count + 1));
        var minimum = gap;
        for (var i = 0; i < count; i++)
        {
            cuts[i] = Math.Min(Math.Max(cuts[i], minimum), 1 - gap * (count - i));
            minimum = cuts[i] + gap;
        }
        for (var i = count - 2; i >= 0; i--)
            cuts[i] = Math.Min(cuts[i], cuts[i + 1] - gap);
        if (!ValidLoftCuts(cuts))
            for (var i = 0; i < count; i++)
                cuts[i] = (double)(i + 1) / (count + 1);
        return cuts;
    }

    private static double[] SpaceLoftCuts(LoftMeasuredSegment segment, double[] cuts)
    {
        var along = Array.ConvertAll(cuts, segment.LengthTo);
        if (along.All(double.IsFinite))
        {
            var apart = ValidLoftCuts(cuts);
            var previous = 0d;
            foreach (var distance in along)
            {
                apart &= distance - previous >= LoftMinimumEdge;
                previous = distance;
            }
            if (apart && segment.Length - previous >= LoftMinimumEdge)
                return cuts;
            if (segment.Length > LoftMinimumEdge * (along.Length + 1))
                SpaceAtLeast(along, LoftMinimumEdge, segment.Length);
            else
                for (var i = 0; i < along.Length; i++)
                    along[i] = segment.Length * (i + 1) / (along.Length + 1);
            var adjusted = Array.ConvertAll(along, segment.ParameterAtLength);
            if (ValidLoftCuts(adjusted))
                return adjusted;
        }
        if (!ValidLoftCuts(cuts))
            SpaceAtLeast(cuts, CircleAngleTolerance, 1);
        return cuts;

        static void SpaceAtLeast(double[] positions, double gap, double range)
        {
            var minimum = gap;
            for (var i = 0; i < positions.Length; i++)
            {
                positions[i] = Math.Max(positions[i], minimum);
                minimum = positions[i] + gap;
            }
            var next = range;
            for (var i = positions.Length - 1; i >= 0; i--)
            {
                positions[i] = Math.Min(positions[i], next - gap);
                next = positions[i];
            }
        }
    }

    private static double[][] CarryLoftCuts(LoftMeasuredSegment[] source, LoftTracePiece[] target, double[][] cuts)
    {
        var result = new double[cuts.Length][];
        for (var i = 0; i < cuts.Length; i++)
        {
            var from = source[i];
            var piece = target[i];
            if (cuts[i].Length == 0 || from.Geometry is (ProfileLine or ProfileArc) && piece.Segment is (ProfileLine or ProfileArc))
            {
                result[i] = cuts[i];
                continue;
            }
            var to = new LoftMeasuredSegment(piece.Segment, piece.Length, cacheChords: false);
            result[i] = Array.ConvertAll(cuts[i], t => to.ParameterAtLength(from.LengthTo(t) / from.Length * to.Length));
        }
        return result;
    }

    private static LoftTracePiece[] CutLoftTrace(LoftTracePiece[] pieces, double[][] cuts, bool[][]? features = null)
    {
        var result = new List<LoftTracePiece>(pieces.Length);
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var breaks = cuts[i];
            if (breaks.Length == 0)
            {
                result.Add(piece);
                continue;
            }
            if (!ValidLoftCuts(breaks))
                throw NoLoftCorrespondence();
            var measured = new LoftMeasuredSegment(piece.Segment, piece.Length, cacheChords: false);
            var first = 0d;
            for (var j = 0; j <= breaks.Length; j++)
            {
                var last = j < breaks.Length ? breaks[j] : 1;
                var part = measured.Extract(first, last);
                var length = part is ProfileLine line ? line.Start.DistanceTo(line.End) :
                    part is ProfileArc arc ? arc.Radius * Math.Abs(arc.SweepRadians) : IntegrateLoftSegment(part, default).Length;
                if (!(length > 0 && double.IsFinite(length)))
                    throw NoLoftCorrespondence();
                var feature = j == 0 ? piece.IsFeature : features is null || features[i][j - 1];
                result.Add(new(part, length, piece.From, feature));
                first = last;
            }
        }
        return [.. result];
    }
}
