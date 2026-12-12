// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edge.rs::find_radial_sector_between and the trim handoff in
// topology/brep/p7.rs::glue_edges_general_searching for a swept exterior sheet.

using static TedToolkit.Geometry.BrepStitcher;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private int? FindCurvedSweepSector(SweepBoundaryWalk boundary, BrepEdge[] activeEdges,
        IReadOnlyDictionary<int, BrepEdgeUseReference> source, bool[] carrierForward,
        BrepEdgeId keep, BrepEdgeId donor, int candidate, CancellationToken cancellationToken)
    {
        var kept = boundary.ReadEdgeUses(keep);
        var moved = boundary.ReadEdgeUses(donor);
        var target = ComposeCurvedSweepSector(boundary, activeEdges, source, carrierForward, keep, kept, donor, moved,
            out var placed, cancellationToken);
        var candidateOccurrence = placed[candidate];
        var candidateSide = boundary.ReadFaceUse(candidate);
        var candidateEdge = activeEdges[donor.Index];
        var primarySame = boundary.IsSame(kept[0]);
        var distinctFaces = kept.Select(id => boundary.ReadFaceUse(id).Face).Distinct().Count();

        // Source searches all clear at-edge stations first, then retries with the curved step-off
        // classifier. The current paired list is rebuilt at each donor insertion.
        for (var station = 0; station < 10; station++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fraction = Fraction(station);
            foreach (var coedge in kept)
            {
                if (!boundary.IsSame(coedge))
                    continue;
                bool? inside;
                try
                {
                    inside = target.ClassifyBooleanSectorAtEdge(placed[coedge], boundary.ReadFaceUse(coedge), fraction,
                        target, candidateOccurrence, candidateSide, candidateEdge, cancellationToken);
                }
                catch (ArithmeticException)
                {
                    inside = null;
                }
                if (inside is true)
                    return coedge;
                if (inside is null)
                    break;
            }
        }

        for (var station = 0; station < 10; station++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fraction = Fraction(station);
            for (var at = 0; at < kept.Length; at++)
            {
                var coedge = kept[at];
                if (!boundary.IsSame(coedge))
                    continue;
                BrepRadialFaceClass classification;
                try
                {
                    if (!target.TryClassifyFaceInRadialSector(placed[coedge], boundary.ReadFaceUse(coedge), fraction,
                            candidateOccurrence, candidateSide, out classification, target, cancellationToken,
                            useNativeParting: true))
                        return null;
                }
                catch (ArithmeticException)
                {
                    return null;
                }

                if (classification == BrepRadialFaceClass.Outside || distinctFaces > 2 &&
                    classification is (BrepRadialFaceClass.ZeroSector or BrepRadialFaceClass.ZeroSectorMate))
                    continue;
                var radial = (at + (primarySame ? kept.Length - 1 : 1)) % kept.Length;
                return classification switch
                {
                    BrepRadialFaceClass.CoincidentSectorMate => kept[at ^ 1],
                    BrepRadialFaceClass.CoincidentRadial or BrepRadialFaceClass.ZeroSectorMate => kept[radial],
                    BrepRadialFaceClass.CoincidentRadialMate => kept[radial ^ 1],
                    _ => coedge,
                };
            }
        }
        return null;

        double Fraction(int station) => station == 0 ? .5 : carrierForward[keep.Index] ? station / 11d : 1 - station / 11d;
    }

    private Brep ComposeCurvedSweepSector(SweepBoundaryWalk boundary, BrepEdge[] activeEdges,
        IReadOnlyDictionary<int, BrepEdgeUseReference> source, bool[] carrierForward, BrepEdgeId keep,
        int[] kept, BrepEdgeId donor, int[] moved, out Dictionary<int, BrepEdgeUseReference> placed,
        CancellationToken cancellationToken)
    {
        var loops = (BrepLoop[])_loops.Clone();
        var edited = new Dictionary<BrepLoopId, BrepTrim[]>();
        var occurrences = new Dictionary<int, BrepEdgeUseReference>(kept.Length + moved.Length);
        var radial = new BrepEdgeUseReference[]?[_edges.Length];
        var trimSurvives = new Dictionary<(BrepEdgeId Original, BrepEdgeId Carrier, bool Reversed), bool>();
        WriteCycle(keep, kept);
        WriteCycle(donor, moved);
        foreach (var (id, trims) in edited)
            loops[id.Index] = new(trims, loops[id.Index].Vertex);
        placed = occurrences;
        return new(_vertices, activeEdges, loops, _faces, _shells, _regions, radial, tolerance: Tolerance);

        void WriteCycle(BrepEdgeId edge, int[] uses)
        {
            var cycle = radial[edge.Index] = new BrepEdgeUseReference[uses.Length / 2];
            var forward = carrierForward[edge.Index];
            var sameOrder = forward == boundary.IsSame(uses[0]);
            for (var i = 0; i < cycle.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var coedge = uses[2 * i];
                var first = source[coedge];
                var mate = source[uses[2 * i + 1]];
                if (first != mate)
                    throw new InvalidOperationException("A source curved coedge pair needs one natural trim occurrence.");
                var loopId = GetFace(first.Face).Loops[first.LoopIndex];
                var trim = GetLoop(loopId).GetTrim(first.TrimIndex);
                var side = boundary.ReadFaceUse(coedge);
                var reversed = (boundary.IsSame(coedge) != forward) ^ side.IsReversed;
                if (trim.Edge != edge || trim.IsReversed != reversed)
                {
                    var previous = trim.Edge!.Value;
                    var inverted = trim.IsReversed != reversed;
                    var key = (previous, edge, inverted);
                    if (!trimSurvives.TryGetValue(key, out var keepTrim))
                    {
                        keepTrim = !inverted && KeepSharedCurveTrim(activeEdges[edge.Index], _edges[previous.Index]);
                        trimSurvives.Add(key, keepTrim);
                    }
                    // The native edge glue clears the donor pcurve when it no longer matches
                    // the surviving carrier. EvaluateBinormal recovers it from that carrier.
                    trim = trim with { Edge = edge, IsReversed = reversed, ParameterCurve = keepTrim ? trim.ParameterCurve : null! };
                    if (!edited.TryGetValue(loopId, out var trims))
                    {
                        var original = GetLoop(loopId);
                        edited.Add(loopId, trims = Enumerable.Range(0, original.TrimCount).Select(original.GetTrim).ToArray());
                    }
                    trims[first.TrimIndex] = trim;
                }
                var occurrence = new BrepEdgeUseReference(first.Face, first.LoopIndex, first.TrimIndex, reversed);
                occurrences.Add(coedge, occurrence);
                occurrences.Add(uses[2 * i + 1], occurrence);
                cycle[sameOrder ? i : cycle.Length - 1 - i] = occurrence;
            }
        }

        static bool KeepSharedCurveTrim(BrepEdge survivor, BrepEdge previous)
        {
            if (Math.Abs(survivor.Interval.Min - previous.Interval.Min) >= BinormalEffectiveZero ||
                Math.Abs(survivor.Interval.Max - previous.Interval.Max) >= BinormalEffectiveZero)
                return false;
            if (ReferenceEquals(survivor.Curve, previous.Curve))
                return true;
            var zone = survivor.Tolerance;
            if (!(zone > 0))
                return false;
            var gap = survivor.Curve.EstimateMaximumGapTo(previous.Curve, options: new(SampleCount: 4, StopAbove: zone / 100));
            if (gap.Distance >= zone / 1000)
                return false;
            var at = survivor.Interval.Evaluate(.45678);
            var a = survivor.Curve.Evaluate(at);
            var b = previous.Curve.Evaluate(at);
            var dimension = Math.Max(Math.Abs(a.X), Math.Max(Math.Abs(a.Y), Math.Abs(a.Z)));
            return a.OffsetFrom(b).Length < BinormalEffectiveZero * (1 + dimension);
        }
    }
}
