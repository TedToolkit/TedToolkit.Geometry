// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ordinary, closed common-edge classification in boolean/merge/p4.rs::{mark_common,classify_edge_faces}.

namespace TedToolkit.Geometry;

internal sealed record BooleanOrderedClassification(
    (BrepEdgeId First, BrepEdgeId Second)[] CommonEdges, BrepFaceId[] OtherFaceOrder);

public sealed partial class Brep
{
    private static (BooleanFragmentBody First, BooleanFragmentBody Second, BooleanOrderedClassification Order)?
        TryClassifyByCommonEdgeOrder(ProtoBodyFaceIntersections intersections, ProtoFaceSectionImprint first,
            ProtoFaceSectionImprint second, BrepFaceUse?[] firstSides, BrepFaceUse?[] secondSides, CancellationToken token)
    {
        if (!intersections.Topology.HasCoincidentLineEdges)
            return null;

        var pairs = new HashSet<(BrepEdgeId First, BrepEdgeId Second)>();
        foreach (var (key, edge) in first.Edges)
        {
            if (key.IsSecond || !second.Edges.TryGetValue((key.Edge, true), out var other))
                return null;
            pairs.Add((edge, other));
        }
        if (pairs.Count == 0 || second.Edges.Count != first.Edges.Count ||
            !ReadClosedMarkedEdges(first.Body, pairs.Select(pair => pair.First), out var firstMarks) ||
            !ReadClosedMarkedEdges(second.Body, pairs.Select(pair => pair.Second), out var secondMarks))
            return null;

        var a = new CommonEdgeOperand(first, firstSides, firstMarks, token);
        var b = new CommonEdgeOperand(second, secondSides, secondMarks, token);
        // kernel_adapter::common_edges walks the primary's held edge list.
        var ordered = pairs.OrderBy(pair => first.Body.GetEdge(pair.First).HeldEdgeOrder?.OriginalOrder is >= 0 ? 0 : 1)
            .ThenBy(pair => first.Body.GetEdge(pair.First).HeldEdgeOrder?.OriginalOrder is >= 0 and var rank ? rank : pair.First.Index)
            .ToArray();
        foreach (var (edge, mate) in ordered)
        {
            token.ThrowIfCancellationRequested();
            if (!ReadPair(a, edge, b, mate, token) || !ReadPair(b, mate, a, edge, token))
                return null;
        }
        if (!a.IsComplete() || !b.IsComplete())
            return null;
        return (a.ToFragment(), b.ToFragment(), new(ordered, b.FaceOrder.ToArray()));
    }

    private static bool ReadClosedMarkedEdges(Brep body, IEnumerable<BrepEdgeId> edges, out HashSet<BrepEdgeId> marks)
    {
        marks = [];
        var degree = new Dictionary<BrepVertexId, int>();
        foreach (var id in edges)
        {
            if (!marks.Add(id) || body.GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face ||
                body.GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end } || start == end)
                return false;
            degree[start] = degree.GetValueOrDefault(start) + 1;
            degree[end] = degree.GetValueOrDefault(end) + 1;
        }
        return degree.Values.All(value => value == 2);
    }

    private static bool ReadPair(CommonEdgeOperand source, BrepEdgeId edge, CommonEdgeOperand other, BrepEdgeId mate,
        CancellationToken token)
    {
        var uses = source.Body.GetRadialEdgeUses(edge);
        var walk = source.Body.ReadBooleanCommonEdgeWalk(source.Imprint, edge, uses);
        var opposingWalk = other.Body.ReadBooleanCommonEdgeWalk(other.Imprint, mate, other.Body.GetRadialEdgeUses(mate));
        for (var i = 0; i < uses.Length; i++)
        {
            var use = ReadBooleanCommonEdgeOccurrence(uses, walk, i);
            if (source.Locations[use.Face.Index] != BooleanFaceLocation.Undetermined)
                continue;
            var side = OrientBooleanCommonEdgeUse(use, walk.PrimaryIncreasing);
            // Coincident faces use a separate editing pass in p4. This path publishes
            // classifications only when every selected component has an ordinary sector.
            if (other.Body.FindBooleanCommonEdgeSector(mate, source.Body, use, side, other.Regions, token, opposingWalk)
                is not { Classification: BrepRadialFaceClass.Inside, Region: var region })
                return false;
            var location = other.Body.GetRegion(region).IsVoid ? BooleanFaceLocation.Outside : BooleanFaceLocation.Inside;
            source.MarkComponent(use.Face, location, token);
        }
        return true;
    }

    private sealed class CommonEdgeOperand(ProtoFaceSectionImprint imprint, BrepFaceUse?[] sides,
        HashSet<BrepEdgeId> marked, CancellationToken cancellationToken)
    {
        internal ProtoFaceSectionImprint Imprint => imprint;
        internal Brep Body => imprint.Body;
        internal Dictionary<BrepFaceUse, BrepRegionId?> Regions { get; } = imprint.Body.ReadBooleanCommonEdgeRegions(cancellationToken);
        internal BooleanFaceLocation[] Locations { get; } = new BooleanFaceLocation[sides.Length];
        internal List<BrepFaceId> FaceOrder { get; } = [];

        internal BooleanFragmentBody ToFragment() => new(Imprint, [.. Locations], [.. sides]);

        internal bool IsComplete()
        {
            for (var i = 0; i < sides.Length; i++)
                if (sides[i].HasValue && Locations[i] == BooleanFaceLocation.Undetermined)
                    return false;
            return true;
        }

        internal void MarkComponent(BrepFaceId face, BooleanFaceLocation location, CancellationToken token)
        {
            var stack = new Stack<BrepFaceId>();
            stack.Push(face);
            while (stack.TryPop(out var current))
            {
                token.ThrowIfCancellationRequested();
                Locations[current.Index] = location;
                FaceOrder.Add(current);
                foreach (var edge in Body.GetFaceEdgeIds(current))
                {
                    if (!marked.Add(edge))
                        continue;
                    foreach (var use in Body.GetRadialEdgeUses(edge))
                        if (Locations[use.Face.Index] == BooleanFaceLocation.Undetermined && !stack.Contains(use.Face))
                            stack.Push(use.Face);
                }
            }
        }
    }
}
