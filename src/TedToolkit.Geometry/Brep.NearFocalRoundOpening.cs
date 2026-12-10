// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the paired stock-face trims in blend/fillet_executive/session and blend_corner/end.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record NearFocalOpening(Brep Retained, BrepEdgeId[] Boundary, BrepEdgeId[] HeldPieces, BrepVertexId[] HeldStations);

    private readonly record struct FocalHeldCut(BrepEdgeId Edge, double Parameter, BrepVertexId RemovedCorner, BrepVertexId Node);

    private NearFocalOpening? PrepareNearFocalOpening(NearFocalRoundPair pair, NearFocalUpperClosure terminal, double tolerance,
        CancellationToken token)
    {
        var low = pair.LowerEnd;
        var high = pair.UpperEnd;
        var flat = pair.Plane;
        var curved = pair.Cylinder;
        var flatOuter = flat.Form.CreateIsoCurveAtV(0);
        var flatPocket = flat.Form.CreateIsoCurveAtV(1);
        var curvedOuter = curved.Form.CreateIsoCurveAtV(0);
        var curvedPocket = curved.Form.CreateIsoCurveAtV(1);
        var farOuter = terminal.Form.CreateIsoCurveAtV(0);
        var farPocket = terminal.Form.CreateIsoCurveAtV(1);
        var previous = GetEdge(flat.Guide).StartVertex!.Value;
        if (!TryReadNearFocalLowerClock(pair.TangentSeam, flatOuter.Evaluate(flat.Clock.Max), tolerance / 8, out var jointParameter) ||
            !TryReadNearFocalLowerClock(high.TangentRuling, curvedOuter.Evaluate(curved.Clock.Max), tolerance / 8, out var highParameter))
            return null;

        var split = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        var vertices = _vertices.ToList();
        var cuts = new[]
        {
            AddCut(low.OuterEdge, low.OuterParameter, previous), AddCut(low.PocketEdge, low.PocketParameter, previous),
            AddCut(pair.TangentSeam, jointParameter, pair.Joint), AddCut(high.TangentRuling, highParameter, high.Vertex),
        };
        var (divided, pieces) = ApplyBoundarySplits(vertices.ToArray(), split, token, preserveMatchedTrimParameters: true);
        var useLowOuter = vertices[cuts[0].Node.Index].Point;
        var useLowPocket = vertices[cuts[1].Node.Index].Point;
        var useJoinOuter = vertices[cuts[2].Node.Index].Point;
        var useHighOuter = vertices[cuts[3].Node.Index].Point;
        var useJoinPocket = pair.JointSection.Evaluate(pair.JointSection.DomainEnd);
        var useHighPocket = terminal.Transition.Evaluate(terminal.Transition.DomainEnd);
        var useFarOuter = terminal.EndSection.Evaluate(terminal.EndSection.DomainStart);
        var useFarPocket = terminal.EndSection.Evaluate(terminal.EndSection.DomainEnd);
        var useCorner = GetVertex(high.Vertex).Point;
        var joinUv = flat.PocketTrim.Evaluate(flat.Clock.Max);
        var highUv = curved.PocketTrim.Evaluate(curved.Clock.Max);
        var endOuterUv = terminal.PlaneCut.OwnerTrim.Evaluate(terminal.PlaneCut.OwnerTrim.DomainEnd);
        var endPocketUv = terminal.PocketCut.OwnerTrim.Evaluate(terminal.PocketCut.OwnerTrim.DomainEnd);
        var upperAperture = GetEdge(high.PocketContinuation);
        var heldEnd = upperAperture.StartVertex == high.Vertex ? upperAperture.Interval.Min : upperAperture.Interval.Max;

        // Boundary incidences use the original pcurves at the split clocks. Interior junctions choose one UV
        // on their owner face, shared by the incoming and departing trace before the subdivision.
        if (ReadRetryEdgeUv(low.OuterEdge, flat.OuterFace, cuts[0].Parameter) is not { } flatStart ||
            ReadRetryEdgeUv(pair.TangentSeam, flat.OuterFace, cuts[2].Parameter) is not { } flatEnd ||
            ReadRetryEdgeUv(pair.TangentSeam, curved.OuterFace, cuts[2].Parameter) is not { } curvedStart ||
            ReadRetryEdgeUv(high.TangentRuling, curved.OuterFace, cuts[3].Parameter) is not { } curvedEnd ||
            ReadRetryEdgeUv(high.TangentRuling, high.PlaneFace, cuts[3].Parameter) is not { } continuationStart ||
            ReadRetryEdgeUv(low.PocketEdge, pair.Pocket, cuts[1].Parameter) is not { } pocketStart ||
            ReadRetryEdgeUv(high.PocketContinuation, high.PlaneFace, heldEnd) is not { } cornerOuterUv ||
            ReadRetryEdgeUv(high.PocketContinuation, pair.Pocket, heldEnd) is not { } cornerPocketUv ||
            ReadRetryEdgeUv(low.OuterEdge, low.Face, cuts[0].Parameter) is not { } floorOuterUv ||
            ReadRetryEdgeUv(low.PocketEdge, low.Face, cuts[1].Parameter) is not { } floorPocketUv)
            return null;

        var candidates = new HashSet<BrepFaceId>();
        var barriers = new HashSet<BrepEdgeId>();
        var partitions = new List<(BrepFaceId First, BrepFaceId Second)>();
        if (!Partition(flat.OuterFace,
                Anchor(flat.OuterFace, flatOuter, flat.OuterTrim, useLowOuter, useJoinOuter, flatStart, flatEnd)) ||
            !Partition(curved.OuterFace,
                Anchor(curved.OuterFace, curvedOuter, curved.OuterTrim, useJoinOuter, useHighOuter, curvedStart, curvedEnd)) ||
            !Partition(high.PlaneFace,
                Anchor(high.PlaneFace, farOuter, terminal.PlaneRail, useHighOuter, useFarOuter, continuationStart, endOuterUv),
                Anchor(high.PlaneFace, terminal.PlaneCut.Curve, terminal.PlaneCut.OwnerTrim,
                    useCorner, useFarOuter, cornerOuterUv, endOuterUv)) ||
            !Partition(pair.Pocket,
                Anchor(pair.Pocket, flatPocket, flat.PocketTrim, useLowPocket, useJoinPocket, pocketStart, joinUv),
                Anchor(pair.Pocket, curvedPocket, curved.PocketTrim, useJoinPocket, useHighPocket, joinUv, highUv),
                Anchor(pair.Pocket, farPocket, terminal.PocketRail, useHighPocket, useFarPocket, highUv, endPocketUv),
                Anchor(pair.Pocket, terminal.PocketCut.Curve, terminal.PocketCut.OwnerTrim,
                    useCorner, useFarPocket, cornerPocketUv, endPocketUv)) ||
            !Partition(low.Face, Anchor(low.Face, low.Section, low.PlaneTrim, useLowOuter, useLowPocket, floorOuterUv, floorPocketUv)))
            return null;

        var seed = divided.GetRadialEdgeUses(curved.Guide);
        var adjacent = divided.GetRadialEdgeUses(flat.Guide);
        if (seed.Length != 2 || !TryReadRolloverDiscard(divided, seed[0].Face, candidates, barriers, [], token, out var discard) ||
            discard.Count != partitions.Count || !discard.Contains(seed[1].Face) ||
            partitions.Any(side => discard.Contains(side.First) == discard.Contains(side.Second)) ||
            adjacent.Length != 2 || !adjacent.ToArray().All(use => discard.Contains(use.Face)))
            return null;

        var keptSources = new List<BrepEdgeId>(cuts.Length);
        foreach (var cut in cuts)
        {
            if (!pieces.TryGetValue(cut.Edge, out var children) || children is not [var first, var second])
                return null;
            var old = GetEdge(cut.Edge);
            var (gone, kept) = old.StartVertex == cut.RemovedCorner ? (first, second) : (second, first);
            if (!BothIn(gone, expected: true) || !BothIn(kept, expected: false))
                return null;
            keptSources.Add(kept);
        }

        var retained = divided.RemoveFacesWithMaps([.. discard], out var map, out var vertexMap, out _, token);
        if (retained.Faces.Length != Faces.Length || map.ContainsKey(curved.Guide) || map.ContainsKey(flat.Guide) ||
            keptSources.Any(edge => !map.ContainsKey(edge)) || barriers.Any(edge => !map.ContainsKey(edge)))
            return null;
        var held = new BrepEdgeId[cuts.Length];
        var stations = new BrepVertexId[cuts.Length];
        for (var i = 0; i < cuts.Length; i++)
        {
            var source = cuts[i];
            var old = GetEdge(source.Edge);
            held[i] = map[keptSources[i]];
            var edge = retained.GetEdge(held[i]);
            if (!vertexMap.TryGetValue(source.Node, out var station) ||
                (old.StartVertex == source.RemovedCorner ? edge.StartVertex : edge.EndVertex) != station)
                return null;
            stations[i] = station;
            var interval = old.StartVertex == source.RemovedCorner ? new ParameterInterval(source.Parameter, old.Interval.Max) :
                new ParameterInterval(old.Interval.Min, source.Parameter);
            if (!ReferenceEquals(edge.Curve, old.Curve) || edge.Interval != interval ||
                !RetainsRetryEdgeTrims(source.Edge, retained, held[i], clip: true))
                return null;
        }
        var boundary = barriers.Select(edge => map[edge]).ToArray();
        return boundary.Length == 9 && boundary.All(id => retained.GetRadialEdgeUses(id).Length == 1) &&
            Enumerable.Range(0, retained.Edges.Length).Count(i => retained.GetRadialEdgeUses(new(i)).Length == 1) == boundary.Length
            ? new(retained, boundary, held, stations) : null;

        FocalHeldCut AddCut(BrepEdgeId id, double parameter, BrepVertexId removed)
        {
            var edge = GetEdge(id);
            if (edge.StartVertex != removed && edge.EndVertex != removed || !edge.Interval.Contains(parameter))
                throw new ArithmeticException("A focal-round split has no incidence on the retained edge.");
            var node = new BrepVertexId(vertices.Count);
            vertices.Add(new(edge.Curve.Evaluate(parameter)) { Tolerance = tolerance });
            split.Add(id, [(parameter, node)]);
            return new(id, parameter, removed, node);
        }

        FaceCutGuide? Anchor(BrepFaceId owner, BSplineCurve curve, ICurve3d parameters, Point3d from, Point3d to,
            Point3d fromUv, Point3d toUv)
        {
            var clock = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (BrepCurveGeometry.ReadExactAffineSpline(parameters, clock) is not { IsClamped: true } uv || !curve.IsClamped ||
                curve.ControlPoints[0].OffsetFrom(from).Length > tolerance / 8 || curve.ControlPoints[^1].OffsetFrom(to).Length > tolerance / 8)
                return null;
            var spatial = PinNearFocalCurve(curve, from, to);
            var trim = PinNearFocalCurve(uv, fromUv, toUv);
            var support = GetFace(owner).Surface;
            return CurveGapQueries.TryBoundLiftGapInDomain(spatial, trim, support, support.ActiveSurfaceBounds, clock, tolerance,
                token, out _, allowPolynomialTaylor: true, usePolynomialPieces: true) ? new(spatial, new(support, trim)) : null;
        }

        bool Partition(BrepFaceId owner, params FaceCutGuide?[] guides)
        {
            if (guides.Any(guide => guide is null) || divided.SplitFaceByTraces(owner, guides.Select(guide => guide!).ToList(),
                    tolerance, token) is not { Regions.Length: 2 } partition)
                return false;
            divided = partition.Body;
            var first = partition.Regions[0].Face;
            var second = partition.Regions[1].Face;
            var cut = divided.GetFaceEdgeIds(first).Intersect(divided.GetFaceEdgeIds(second)).ToArray();
            if (cut.Length != guides.Length || cut.Any(edge => !barriers.Add(edge)))
                return false;
            candidates.Add(first);
            candidates.Add(second);
            partitions.Add((first, second));
            return true;
        }

        bool BothIn(BrepEdgeId id, bool expected) => divided.GetRadialEdgeUses(id) is [var a, var b] &&
            discard.Contains(a.Face) == expected && discard.Contains(b.Face) == expected;
    }

    private static BSplineCurve PinNearFocalCurve(BSplineCurve curve, Point3d from, Point3d to)
    {
        var points = curve.ControlPoints.ToArray();
        points[0] = from;
        points[^1] = to;
        return BSplineCurve.FromControlNet(curve.Degree, points, curve.Knots, curve.Weights);
    }
}
