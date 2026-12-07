// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts split_intersecting_proto_edges in topology/proto_topology/p3.rs.

namespace TedToolkit.Geometry;

internal readonly record struct ProtoEdgePairResolution(int AddedEdges, ReadOnlyMemory<ProtoEdgeId> CombinedEdges = default);

internal sealed partial class ProtoTopologyManager
{
    // Null indicates a pair without a supported search or a subdivision that could not be established.
    internal ProtoEdgePairResolution? SplitIntersectingEdges(ProtoEdgeId firstId, ProtoEdgeId secondId,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var first = GetEdge(firstId);
        var second = GetEdge(secondId);
        if (firstId == secondId || HasCommonEnd(first, second) || GetOverlappingEdges(firstId).Contains(secondId))
            return new ProtoEdgePairResolution();
        if (IntersectGuides(first, second) is not { } intersections)
            return null;

        var firstStations = new SortedSet<double>();
        var secondStations = new SortedSet<double>();
        foreach (var hit in intersections.Points)
        {
            firstStations.Add(ReadSourceParameter(first, hit.FirstParameter));
            secondStations.Add(ReadSourceParameter(second, hit.SecondParameter));
        }

        var overlaps = intersections.Overlaps;
        if (overlaps.Length != 0 && (!first.Start.HasValue || !first.End.HasValue || !second.Start.HasValue || !second.End.HasValue))
            return null;
        foreach (var overlap in overlaps)
        {
            firstStations.Add(overlap.FirstParameters.Min);
            firstStations.Add(overlap.FirstParameters.Max);
            secondStations.Add(overlap.SecondStartParameter);
            secondStations.Add(overlap.SecondEndParameter);
        }
        if (!AlignOverlapStations(first, second, firstStations, secondStations, overlaps, cancellationToken))
            return null;

        var a = PreparePartition(first, firstStations, cancellationToken);
        var b = PreparePartition(second, secondStations, cancellationToken);
        var matches = PrepareOverlapMatches(first, second, a, b, overlaps, cancellationToken);
        if (matches is null || PrepareOverlapMerges(a, b, matches, cancellationToken) is not { } merges)
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        var firstParts = ApplyPartition(firstId, a);
        var secondParts = ApplyPartition(secondId, b);
        var combined = new List<ProtoEdgeId>();
        foreach (var merge in merges)
        {
            var keep = firstParts[merge.First];
            var remove = merge.Second < firstParts.Length ? firstParts[merge.Second] : secondParts[merge.Second - firstParts.Length];
            JoinOverlapEnds(keep, remove, merge.Reversed);
            CombineEdgeDefinitionsAndUses(keep, remove, merge.Reversed);
            if (combined.Count == 0 || combined[^1] != keep)
                combined.Add(keep);
        }
        return new(a.Splits.Count + b.Splits.Count, combined.ToArray());
    }

    private bool AlignOverlapStations(ProtoEdge first, ProtoEdge second, SortedSet<double> firstStations,
        SortedSet<double> secondStations, ReadOnlySpan<SplineCurveOverlap> overlaps, CancellationToken cancellationToken)
    {
        var previousCount = (long)firstStations.Count + secondStations.Count;
        // Each starting station can have at most one image on each side of each paired interval.
        var maximumCount = previousCount * (2L * overlaps.Length + 1);
        while (true)
        {
            foreach (var overlap in overlaps)
            {
                var firstRange = overlap.FirstParameters;
                var secondRange = new ParameterInterval(overlap.SecondStartParameter, overlap.SecondEndParameter);
                if (!ProjectInteriorStations(first, firstRange, firstStations, second, secondRange, secondStations, cancellationToken) ||
                    !ProjectInteriorStations(second, secondRange, secondStations, first, firstRange, firstStations, cancellationToken))
                    return false;
            }
            var count = (long)firstStations.Count + secondStations.Count;
            if (count == previousCount)
                return true;
            if (count > maximumCount)
                return false;
            previousCount = count;
        }
    }

    private bool ProjectInteriorStations(ProtoEdge source, ParameterInterval sourceRange, SortedSet<double> sourceStations,
        ProtoEdge target, ParameterInterval targetRange, SortedSet<double> targetStations, CancellationToken cancellationToken)
    {
        const double eightRelativeUlps = 8 * 2.220446049250313e-16;
        foreach (var parameter in sourceStations.GetViewBetween(sourceRange.Min, sourceRange.Max))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!IsInterior(sourceRange, parameter))
                continue;
            var point = source.Curve.Evaluate(parameter);
            if (ReadInteriorDrop(target.Curve, targetRange, point, _contactTolerance) is not { } counterpart)
                return false;
            var snap = Math.Max(InteriorParameterMargin, Math.Abs(counterpart) * eightRelativeUlps);
            if (targetStations.GetViewBetween(counterpart - snap, counterpart + snap).Count == 0)
                targetStations.Add(counterpart);
        }
        return true;
    }

    private static EdgePartition PreparePartition(ProtoEdge edge, SortedSet<double> parameters, CancellationToken cancellationToken)
    {
        var splits = new List<EdgeSplit>();
        var boundaries = new List<double> { edge.Interval.Min };
        foreach (var parameter in parameters)
        {
            if (PrepareSplit(edge, parameter, cancellationToken) is { } split)
            {
                splits.Add(split);
                boundaries.Add(parameter);
                edge = split.Upper;
            }
        }
        boundaries.Add(edge.Interval.Max);
        return new(splits, boundaries, edge);
    }

    private List<EdgeOverlapMatch>? PrepareOverlapMatches(ProtoEdge first, ProtoEdge second, EdgePartition a, EdgePartition b,
        ReadOnlySpan<SplineCurveOverlap> overlaps, CancellationToken cancellationToken)
    {
        var matches = new List<EdgeOverlapMatch>();
        var secondOffset = a.Splits.Count + 1;
        foreach (var range in overlaps)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var firstStart = ReadBoundaryIndex(first, a, range.FirstParameters.Min);
            var firstEnd = ReadBoundaryIndex(first, a, range.FirstParameters.Max);
            var secondStart = ReadBoundaryIndex(second, b, range.SecondStartParameter);
            var secondEnd = ReadBoundaryIndex(second, b, range.SecondEndParameter);
            var count = firstEnd - firstStart;
            var reversed = secondEnd < secondStart;
            if (firstStart < 0 || secondStart < 0 || secondEnd < 0 || count <= 0 || count != Math.Abs(secondEnd - secondStart))
                return null;

            for (var i = 0; i < count; i++)
            {
                var left = firstStart + i;
                var right = reversed ? secondStart - 1 - i : secondStart + i;
                if (!HaveCertifiedSameRun(a.GuideAt(left), b.GuideAt(right), reversed, _contactTolerance, cancellationToken))
                    return null;
                matches.Add(new(left, secondOffset + right, reversed));
            }
        }
        return matches;
    }

    private List<EdgeOverlapMatch>? PrepareOverlapMerges(EdgePartition a, EdgePartition b, List<EdgeOverlapMatch> matches,
        CancellationToken cancellationToken)
    {
        if (matches.Count <= 1)
            return matches;
        var links = new Dictionary<int, List<(int Part, bool Reversed)>>();
        foreach (var match in matches)
        {
            AddLink(match.First, match.Second, match.Reversed);
            AddLink(match.Second, match.First, match.Reversed);
        }

        var orientations = new Dictionary<int, bool>();
        var merges = new List<EdgeOverlapMatch>();
        var secondOffset = a.Splits.Count + 1;
        foreach (var match in matches)
        {
            var anchor = match.First;
            if (!orientations.TryAdd(anchor, false))
                continue;
            var parts = new List<int> { anchor };
            for (var i = 0; i < parts.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var part = parts[i];
                foreach (var (other, relativeDirection) in links[part])
                {
                    var reversed = orientations[part] ^ relativeDirection;
                    if (!orientations.TryAdd(other, reversed))
                    {
                        if (orientations[other] != reversed)
                            return null;
                        continue;
                    }
                    // A chain of individually close pieces may drift away from the surviving guide.
                    if (part != anchor && !HaveCertifiedSameRun(a.GuideAt(anchor), GuideAt(other), reversed,
                            _contactTolerance, cancellationToken))
                        return null;
                    parts.Add(other);
                    merges.Add(new(anchor, other, reversed));
                }
            }
        }
        return merges;

        ProtoEdgeCurve GuideAt(int index) => index < secondOffset ? a.GuideAt(index) : b.GuideAt(index - secondOffset);

        void AddLink(int part, int other, bool reversed)
        {
            if (!links.TryGetValue(part, out var neighbors))
                links.Add(part, neighbors = []);
            neighbors.Add((other, reversed));
        }
    }

    private int ReadBoundaryIndex(ProtoEdge edge, EdgePartition partition, double parameter)
    {
        var boundaries = partition.Boundaries;
        var index = boundaries.BinarySearch(parameter);
        if (index >= 0)
            return index;
        index = ~index;
        if (index == 0 || index == boundaries.Count)
            return -1;
        var position = edge.Curve.Evaluate(parameter);
        var low = boundaries[index - 1];
        var high = boundaries[index];
        // If the cut was refused, accept only the nearer adjacent boundary within the spatial tolerance.
        return parameter - low <= high - parameter
            ? (position.OffsetFrom(edge.Curve.Evaluate(low, SplineKnotSide.Right)).Length <= _contactTolerance ? index - 1 : -1)
            : (position.OffsetFrom(edge.Curve.Evaluate(high, SplineKnotSide.Left)).Length <= _contactTolerance ? index : -1);
    }

    private void JoinOverlapEnds(ProtoEdgeId keep, ProtoEdgeId remove, bool reversed)
    {
        JoinEnds(GetEdge(keep).Start, reversed ? GetEdge(remove).End : GetEdge(remove).Start);
        JoinEnds(GetEdge(keep).End, reversed ? GetEdge(remove).Start : GetEdge(remove).End);
        void JoinEnds(ProtoVertexId? firstEnd, ProtoVertexId? secondEnd)
        {
            if (firstEnd is { } survivor && secondEnd is { } removed && survivor != removed)
                CombineVertices(survivor, removed);
        }
    }

    private ProtoEdgeId[] ApplyPartition(ProtoEdgeId id, EdgePartition partition)
    {
        var parts = new ProtoEdgeId[partition.Splits.Count + 1];
        for (var i = 0; i < partition.Splits.Count; i++)
        {
            parts[i] = id;
            id = ApplySplit(id, partition.Splits[i]).UpperEdge;
        }
        parts[^1] = id;
        return parts;
    }

    private (SplineCurveIntersection[] Points, SplineCurveOverlap[] Overlaps)? IntersectGuides(ProtoEdge first, ProtoEdge second)
    {
        if (!SupportsPairSearch(first.Curve) || !SupportsPairSearch(second.Curve))
            return null;
        try
        {
            var a = BrepCurveGeometry.ToBoundedSpline(first.Curve, first.Interval, 0);
            var b = BrepCurveGeometry.ToBoundedSpline(second.Curve, second.Interval, 0);
            if (ReferenceEquals(a, b))
                b = new BSplineCurve(b.Degree, b.ControlPoints, b.Knots, b.Weights);
            var hits = a.IntersectCurve(b, _contactTolerance);
            var overlaps = BSplineCurve.JoinContinuousOverlaps(hits.LinearOverlaps.Concat(hits.CurvedOverlaps), a, b);
            for (var i = 0; i < overlaps.Length; i++)
            {
                var range = overlaps[i];
                overlaps[i] = range with
                {
                    FirstParameters = new(ReadSourceParameter(first, range.FirstParameters.Min), ReadSourceParameter(first, range.FirstParameters.Max)),
                    SecondStartParameter = ReadSourceParameter(second, range.SecondStartParameter),
                    SecondEndParameter = ReadSourceParameter(second, range.SecondEndParameter),
                };
            }
            return (hits.Points, overlaps);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool SupportsPairSearch(ICurve3d curve) => curve is Line3d or LineSegment3d or BSplineCurve or Polyline3d;

    private static double ReadSourceParameter(ProtoEdge edge, double parameter) =>
        IsLine(edge.Curve) ? edge.Interval.Evaluate(parameter) : parameter;

    private static bool HasCommonEnd(ProtoEdge first, ProtoEdge second) =>
        first.Start is { } start && (start == second.Start || start == second.End) ||
        first.End is { } end && (end == second.Start || end == second.End);

    private readonly record struct EdgeOverlapMatch(int First, int Second, bool Reversed);

    private sealed record EdgePartition(List<EdgeSplit> Splits, List<double> Boundaries, ProtoEdge Remainder)
    {
        internal ProtoEdgeCurve GuideAt(int index) => index == Splits.Count ? Remainder.Guide : Splits[index].Lower.Guide;
    }
}
