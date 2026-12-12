// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boolean/merge/p2.rs::{make_faceuse_attempt_with,orientation_to_find} and
// topology/edge.rs::add_oriented_eu_pair for a retained exterior shell.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record BooleanMergeRadialCycle(BrepEdgeId Second, BooleanCommonEdgeWalk Walk,
        List<BrepEdgeUseReference> RawOrder);

    private bool HasSingleBooleanSolidShell() =>
        _regions.Length == 2 && _regions[0].IsVoid && !_regions[1].IsVoid &&
        _regions[0].Shells.Length == 1 && _regions[1].Shells.Length == 1;

    private Brep MergeCommonEdgeRadialUses(ProtoFaceSectionImprint primary, Brep other, BooleanOrderedClassification ordered,
        Dictionary<(bool Other, BrepEdgeId Edge), BrepEdgeId> copiedEdges, int firstFaceCount, CancellationToken token)
    {
        var occurrences = WalkEdgeUses();
        var cycles = new Dictionary<BrepEdgeId, BooleanMergeRadialCycle>();
        var sectorCycles = new BrepEdgeUseReference[]?[_edges.Length];
        foreach (var (edge, second) in ordered.CommonEdges)
        {
            token.ThrowIfCancellationRequested();
            var id = copiedEdges[(false, edge)];
            var uses = primary.Body.GetRadialEdgeUses(edge);
            var walk = primary.Body.ReadBooleanCommonEdgeWalk(primary, edge, uses);
            var order = new List<BrepEdgeUseReference>(4);
            for (var i = 0; i < uses.Length; i++)
            {
                var source = ReadBooleanCommonEdgeOccurrence(uses, walk, i);
                order.Add(occurrences[id.Index]!.Single(use => use.Face == source.Face));
            }
            var cycle = new BooleanMergeRadialCycle(second, walk with { Anchor = 0 }, order);
            cycles.Add(id, cycle);
            sectorCycles[id.Index] = ReadSectorOrder(cycle);
        }

        var regions = primary.Body.ReadBooleanCommonEdgeRegions(token);
        var exterior = new BrepRegionId(0);
        var insertions = new List<(BrepEdgeId Edge, BrepEdgeUseReference Incoming, int PrecedingPair)>();
        foreach (var sourceFace in ordered.OtherFaceOrder)
        {
            token.ThrowIfCancellationRequested();
            var face = new BrepFaceId(sourceFace.Index + firstFaceCount);
            var side = _shells[0].Faces[face.Index];
            var view = new Brep(_vertices, _edges, _loops, _faces, _shells, _regions, sectorCycles, tolerance: Tolerance);
            insertions.Clear();
            foreach (var id in GetFaceEdgeIds(face))
            {
                if (!cycles.TryGetValue(id, out var cycle))
                    continue;
                var incoming = occurrences[id.Index]!.Single(use => use.Face == face);
                var original = ReadOtherOccurrence(other.GetRadialEdgeUses(cycle.Second), sourceFace);
                var sourceSide = new BrepFaceUse(sourceFace, side.IsReversed);
                var increasing = incoming.IsUpper == side.IsReversed;
                // The incoming face is copied into the infinite region. Until the new
                // shell closes, both of the previously copied sides bound this region.
                if (view.FindBooleanCommonEdgeSector(id, other, original, sourceSide, regions, token,
                        cycle.Walk with { PrimaryIncreasing = !cycle.Walk.PrimaryIncreasing }, exterior, increasing)
                    is not { } sector)
                    throw new InvalidOperationException("The Boolean merge could not find a radial sector for a retained face.");
                var index = cycle.RawOrder.FindIndex(use => use.Face == sector.Side.Face);
                var holdsFirstUse = cycle.RawOrder[index].IsUpper == sector.Side.IsReversed;
                var preceding = holdsFirstUse == cycle.Walk.PrimaryIncreasing
                    ? (index + cycle.RawOrder.Count - 1) % cycle.RawOrder.Count : index;
                insertions.Add((id, incoming, preceding));
            }
            foreach (var (id, incoming, preceding) in insertions)
            {
                var cycle = cycles[id];
                cycle.RawOrder.Insert(preceding + 1, incoming);
                sectorCycles[id.Index] = ReadSectorOrder(cycle);
            }
            regions.Add(side, exterior);
            regions.Add(side with { IsReversed = !side.IsReversed }, exterior);
        }

        var radial = new BrepEdgeUseReference[]?[_edges.Length];
        foreach (var (edge, cycle) in cycles)
            radial[edge.Index] = ReadCycle(cycle.RawOrder, reverse: cycle.Walk.PrimaryIncreasing);
        var outer = _shells[0].Faces;
        var innerFirst = ReverseSides(outer[..firstFaceCount]);
        var innerOther = ReverseSides(outer[firstFaceCount..]);
        BrepShell[] shells = [_shells[0], new(new(1), innerFirst), new(new(2), innerOther)];
        BrepRegion[] resultRegions = [_regions[0], new(false, [new(1)]), new(false, [new(2)])];
        var result = new Brep(_vertices, _edges, _loops, _faces, shells, resultRegions, radial, tolerance: Tolerance);
        result.EnsureBooleanSolidResult(token);
        if (result.CheckTopology(token).Length != 0)
            throw new InvalidOperationException("The Boolean merge could not close its retained material shells.");
        return result.ReanchorAuthoredRadialUses(token);

        static BrepEdgeUseReference ReadOtherOccurrence(ReadOnlySpan<BrepEdgeUseReference> uses, BrepFaceId face)
        {
            foreach (var use in uses)
                if (use.Face == face)
                    return use;
            throw new InvalidOperationException("The copied Boolean face has no occurrence on its common edge.");
        }

        static BrepFaceUse[] ReverseSides(ReadOnlySpan<BrepFaceUse> sides)
        {
            var result = sides.ToArray();
            for (var i = 0; i < result.Length; i++)
                result[i] = result[i] with { IsReversed = !result[i].IsReversed };
            return result;
        }

        // The radial sector query walks the other convention from the record's validation cycle.
        static BrepEdgeUseReference[] ReadSectorOrder(BooleanMergeRadialCycle cycle) =>
            ReadCycle(cycle.RawOrder, reverse: !cycle.Walk.PrimaryIncreasing);

        static BrepEdgeUseReference[] ReadCycle(List<BrepEdgeUseReference> uses, bool reverse)
        {
            var result = uses.ToArray();
            if (reverse)
                result.AsSpan(1).Reverse();
            return result;
        }
    }
}
