// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct BooleanCommonEdgeSector(BrepFaceUse Side, BrepRegionId Region,
        BrepRadialFaceClass Classification);

    private readonly record struct BooleanCommonEdgeWalk(int Anchor, bool PrimaryIncreasing, bool SameIncreasing);

    private Dictionary<BrepFaceUse, BrepRegionId?> ReadBooleanCommonEdgeRegions(CancellationToken cancellationToken)
    {
        var regions = new Dictionary<BrepFaceUse, BrepRegionId?>();
        foreach (var shell in _shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var side in shell.Faces)
                if (!regions.TryAdd(side, shell.Region))
                    regions[side] = null;
        }
        return regions;
    }

    // boolean/merge/p4.rs::classify_edge_faces reads the first of each mated pair. Those uses
    // all have the primary use's orientation. A managed radial cycle is anchored on the first
    // shell walk occurrence, so the snapshot's anchor must come from the held imprint.
    private bool IsBooleanCommonEdgePrimaryIncreasing(BrepEdgeUseReference primary) =>
        primary.IsUpper == GetFace(primary.Face).FirstSideIsReversed;

    private static BrepFaceUse OrientBooleanCommonEdgeUse(BrepEdgeUseReference occurrence, bool increasing) =>
        new(occurrence.Face, occurrence.IsUpper == increasing);

    private static BrepEdgeUseReference ReadBooleanCommonEdgeOccurrence(ReadOnlySpan<BrepEdgeUseReference> uses,
        BooleanCommonEdgeWalk walk, int index) =>
        uses[(walk.Anchor + (walk.PrimaryIncreasing ? uses.Length - index : index)) % uses.Length];

    private BooleanCommonEdgeWalk ReadBooleanCommonEdgeWalk(ProtoFaceSectionImprint imprint, BrepEdgeId edge,
        ReadOnlySpan<BrepEdgeUseReference> uses)
    {
        if (GetEdge(edge) is not { HeldEdgeOrder: { } held } model)
            return new(0, IsBooleanCommonEdgePrimaryIncreasing(uses[0]), true);
        imprint.FaceDescendants.TryGetValue(held.PrimaryFace, out var descendants);
        for (var i = 0; i < uses.Length; i++)
            if (uses[i].Face == held.PrimaryFace || !descendants.IsDefaultOrEmpty && descendants.Contains(uses[i].Face))
                return new(i, held.PrimaryIncreasing, !model.RayTraversalIsReversed);
        return new(0, held.PrimaryIncreasing, !model.RayTraversalIsReversed);
    }

    // topology/edge.rs::find_radial_sector_between searches Same uses in stored order, with
    // the at-edge search across stations completed before stepping any of the faces off the edge.
    private BooleanCommonEdgeSector? FindBooleanCommonEdgeSector(BrepEdgeId edgeId, Brep source,
        BrepEdgeUseReference sourceUse, BrepFaceUse sourceSide, IReadOnlyDictionary<BrepFaceUse, BrepRegionId?> regions,
        CancellationToken cancellationToken, BooleanCommonEdgeWalk? heldWalk = null,
        BrepRegionId? requiredRegion = null, bool? requiredIncreasing = null)
    {
        var uses = GetRadialEdgeUses(edgeId);
        if (uses.IsEmpty)
            return null;
        foreach (var use in uses)
        {
            if (regions.GetValueOrDefault(new(use.Face, false)) is null ||
                regions.GetValueOrDefault(new(use.Face, true)) is null)
                return null;
        }

        var walk = heldWalk ?? new(0, IsBooleanCommonEdgePrimaryIncreasing(uses[0]), true);
        var increasing = requiredIncreasing ?? walk.SameIncreasing;
        if (requiredRegion.HasValue)
        {
            BrepFaceUse? only = null;
            for (var i = 0; i < uses.Length; i++)
            {
                var use = ReadBooleanCommonEdgeOccurrence(uses, walk, i);
                var side = OrientBooleanCommonEdgeUse(use, increasing);
                if (regions[side] != requiredRegion)
                    continue;
                if (only.HasValue)
                {
                    only = null;
                    break;
                }
                only = side;
            }
            if (only.HasValue)
                return new(only.Value, requiredRegion.Value, BrepRadialFaceClass.Inside);
        }
        var (_, _, sourceEdge) = source.RequireFaceEdgeUse(sourceUse, sourceSide, 0);
        for (var station = 0; station < 10; station++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fraction = ReadFraction(station);
            for (var i = 0; i < uses.Length; i++)
            {
                var use = ReadBooleanCommonEdgeOccurrence(uses, walk, i);
                var side = OrientBooleanCommonEdgeUse(use, increasing);
                if (requiredRegion.HasValue && regions[side] != requiredRegion)
                    continue;
                bool? inside;
                try
                {
                    inside = ClassifyBooleanSectorAtEdge(use, side, fraction, source, sourceUse, sourceSide,
                        sourceEdge, cancellationToken);
                }
                catch (ArithmeticException)
                {
                    inside = null;
                }
                if (inside is true)
                    return new(side, regions[side]!.Value, BrepRadialFaceClass.Inside);
                if (inside is null)
                    break;
            }
        }

        for (var station = 0; station < 10; station++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fraction = ReadFraction(station);
            for (var i = 0; i < uses.Length; i++)
            {
                var use = ReadBooleanCommonEdgeOccurrence(uses, walk, i);
                var side = OrientBooleanCommonEdgeUse(use, increasing);
                if (requiredRegion.HasValue && regions[side] != requiredRegion)
                    continue;
                BrepRadialFaceClass classification;
                try
                {
                    if (!TryClassifyFaceInRadialSector(use, side, fraction, sourceUse, sourceSide, out classification,
                            source, cancellationToken))
                        return null;
                }
                catch (ArithmeticException)
                {
                    return null;
                }

                if (classification == BrepRadialFaceClass.Outside)
                    continue;
                if (classification is (BrepRadialFaceClass.ZeroSector or BrepRadialFaceClass.ZeroSectorMate) &&
                    uses.Length > 2 && uses.ToArray().Select(occurrence => occurrence.Face).Distinct().Count() > 2)
                    continue;

                var result = classification switch
                {
                    BrepRadialFaceClass.CoincidentSectorMate => side with { IsReversed = !side.IsReversed },
                    BrepRadialFaceClass.CoincidentRadial or BrepRadialFaceClass.ZeroSectorMate =>
                        ReadRadialSector(use, side).Side,
                    BrepRadialFaceClass.CoincidentRadialMate => OrientBooleanCommonEdgeUse(
                        ReadRadialSector(use, side).Opposite!.Value, increasing),
                    _ => side,
                };
                return new(result, regions[result]!.Value, classification);
            }
        }
        return null;

        double ReadFraction(int station) => station == 0 ? .5 :
            walk.SameIncreasing ? station / 11d : 1 - station / 11d;
    }

    // query/edge.rs::radial_sector_classify_at_edge evaluates the three binormals at one
    // common station with a separate corresponding parameter on the opposite edge.
    private bool? ClassifyBooleanSectorAtEdge(BrepEdgeUseReference sectorUse, BrepFaceUse sectorSide, double fraction,
        Brep source, BrepEdgeUseReference sourceUse, BrepFaceUse sourceSide, BrepEdge sourceEdge,
        CancellationToken cancellationToken)
    {
        var (neighbor, neighborSide, edge, lamina) = ReadRadialSector(sectorUse, sectorSide);
        if (neighbor is not { } partner)
            return null;

        var parameter = edge.Interval.Evaluate(fraction);
        var origin = edge.Curve.Evaluate(parameter, EdgeUseEvaluationSide(fraction));
        var reach = edge.Tolerance + sourceEdge.Tolerance;
        if (!double.IsFinite(reach))
            return null;

        double? sourceParameter = null;
        for (var scale = 1d; scale < 1e6 && sourceParameter is null; scale *= 10)
        {
            cancellationToken.ThrowIfCancellationRequested();
            sourceParameter = sourceEdge.Curve.DropPoint(origin, new(CurvePointQuery.Closest, reach * scale),
                sourceEdge.Interval).Solution?.Parameters.Min;
        }

        if (sourceParameter is not { } matched ||
            !TryGetEdgeUseBinormal(sectorUse, parameter, sectorSide, out var first) ||
            !TryGetEdgeUseBinormal(partner, parameter, neighborSide, out var second) ||
            !source.TryGetEdgeUseBinormal(sourceUse, matched, sourceSide, out var candidate) ||
            !first.Tangent.TryNormalizeDirection(out var axis) ||
            !TryReadSectorDirections(first.Binormal, second.Binormal, ProjectAcross(axis, candidate.Binormal),
                out var a, out var b, out var c))
            return null;

        var angles = new SectorAngles(a.AngleTo(b), a.AngleTo(c), b.AngleTo(c));
        if (angles.NeedsMoreSteps)
            return lamina && angles.FirstToCandidate > StepAngle ? true : null;
        return lamina || IsDirectionInsideSector(c, a, first.Tangent.Cross(first.Binormal), b);
    }
}
