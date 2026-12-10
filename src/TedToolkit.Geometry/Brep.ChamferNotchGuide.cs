// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Preserves the authored notch clocks for the two turns beside a moved spline seam (#19691).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record PreparedChamferNotchGuide(Brep Body, BrepEdgeId Exterior, BrepEdgeId Notch,
        BrepFaceId Cap, BrepFaceId Wall, BrepVertexId FirstMouth, BrepVertexId LastMouth, ParameterInterval[] PieceClocks);

    // Stages one logical notch edge for the existing two-owner chamfer producer.
    internal bool TryPrepareChamferNotchGuide(BrepEdgeId exteriorId, BrepFaceId cap, ReadOnlySpan<BrepEdgeId> notchIds,
        double tolerance, [NotNullWhen(true)] out PreparedChamferNotchGuide? prepared,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        prepared = null;
        if (notchIds.Length != 3 || !(tolerance > 0 && double.IsFinite(tolerance)) || !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            (uint)cap.Index >= (uint)Faces.Length || GetFace(cap).Plane is null || (uint)exteriorId.Index >= (uint)Edges.Length ||
            GetEdge(exteriorId) is not { Curve: BSplineCurve { Degree: 3 }, StartVertex: { } start, EndVertex: { } end } || start == end)
            return false;

        var selected = notchIds.ToArray();
        var selectedSet = selected.ToHashSet();
        if (selectedSet.Count != selected.Length || selectedSet.Contains(exteriorId) ||
            selected.Any(id => (uint)id.Index >= (uint)Edges.Length))
            return false;

        try
        {
            if (!TryReadChamferNotchOwners(selected[0], cap, out var firstCap, out var firstWall) ||
                !TryReadChamferNotchOwners(exteriorId, cap, out _, out var exteriorWall) || firstWall.Face == exteriorWall.Face ||
                ReadSeamCylinder(GetFace(firstWall.Face)) is not { } cylinder ||
                !GetFace(firstWall.Face).NurbsForm.LiesOnAnalyticSupport(cylinder) ||
                !TryReadChamferNotchCircle(GetEdge(selected[0]), out var circle))
                return false;

            var wall = firstWall.Face;
            var capLoop = GetFace(cap).Loops[firstCap.LoopIndex];
            var wallLoop = GetFace(wall).Loops[firstWall.LoopIndex];
            var spatial = new BSplineCurve[selected.Length];
            var capUv = new BSplineCurve[selected.Length];
            var wallUv = new BSplineCurve[selected.Length];
            var clocks = new ParameterInterval[selected.Length];
            var capSlots = new int[selected.Length];
            var wallSlots = new int[selected.Length];
            var removedVertices = new BrepVertexId[selected.Length - 1];
            var zone = GetEdge(selected[0]).Tolerance;
            var proof = Math.Min(zone, tolerance);
            var current = start;
            for (var i = 0; i < selected.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = selected[i];
                var piece = GetEdge(id);
                var range = piece.Interval;
                if (piece is not { Curve: BSplineCurve curve, EndVertex: { } next, MassAttribute: null, RayTraversalIsReversed: false } ||
                    piece.StartVertex != current || next == current || piece.Tolerance != zone || !(range.Length > 0) ||
                    i > 0 && range.Min != clocks[i - 1].Max || !TryReadChamferNotchCircle(piece, out var localCircle) ||
                    !SameChamferNotchCircle(localCircle, circle, proof) ||
                    !TryReadChamferNotchOwners(id, cap, out var capUse, out var wallUse) || wallUse.Face != wall ||
                    capUse.LoopIndex != firstCap.LoopIndex || wallUse.LoopIndex != firstWall.LoopIndex ||
                    !TryReadChamferNotchTrim(capLoop, capUse, range, out var capTrim) ||
                    !TryReadChamferNotchTrim(wallLoop, wallUse, range, out var wallTrim))
                    return false;

                spatial[i] = curve.Extract(range);
                capUv[i] = capTrim;
                wallUv[i] = wallTrim;
                if (ConicSectionForm.FromSpline(circle, spatial[i]) is null)
                    return false;
                if (i > 0 && spatial[i - 1].ControlPoints[^1] != spatial[i].ControlPoints[0])
                    return false;

                clocks[i] = range;
                capSlots[i] = capUse.TrimIndex;
                wallSlots[i] = wallUse.TrimIndex;
                current = next;
                if (i < removedVertices.Length)
                {
                    if (current == start || current == end || GetVertex(current).MassAttribute.HasValue ||
                        _edges.Count(edge => edge.StartVertex == next || edge.EndVertex == next) != 2)
                        return false;
                    removedVertices[i] = current;
                }
            }
            if (current != end || removedVertices[0] == removedVertices[1] ||
                !TryJoinCurve(spatial, proof / 64, out var joined) ||
                ConicSectionForm.FromSpline(circle, joined)?.ReadLabel(joined) is not Circle3d label ||
                !BuildLoop(capLoop, capSlots, capUv, FaceUvRegion.ReadResolution(GetFace(cap).Surface.ActiveSurfaceBounds) / 64, out var newCap) ||
                !BuildLoop(wallLoop, wallSlots, wallUv, FaceUvRegion.ReadResolution(GetFace(wall).Surface.ActiveSurfaceBounds) / 64, out var newWall))
                return false;

            var master = selected[0];
            var edges = (BrepEdge[])_edges.Clone();
            edges[master.Index] = GetEdge(master) with { Curve = joined, CurveLabel = label, EndVertex = end,
                Interval = new(clocks[0].Min, clocks[^1].Max) };
            var loops = (BrepLoop[])_loops.Clone();
            loops[capLoop.Index] = newCap;
            loops[wallLoop.Index] = newWall;
            var compacted = CompactRedundantEdit(edges, loops, _faces, null, [cap, wall], selectedSet);
            var result = compacted.Body;
            if (!compacted.Edges.TryGetValue(master, out var joinedId) || !compacted.Edges.TryGetValue(exteriorId, out var mappedExterior) ||
                !compacted.Vertices.TryGetValue(start, out var firstMouth) || !compacted.Vertices.TryGetValue(end, out var lastMouth) ||
                selected.Skip(1).Any(compacted.Edges.ContainsKey) || removedVertices.Any(compacted.Vertices.ContainsKey) ||
                result.Edges.Length != Edges.Length - 2 || result.Vertices.Length != Vertices.Length - 2 ||
                result.GetVertex(firstMouth) != GetVertex(start) || result.GetVertex(lastMouth) != GetVertex(end) ||
                result.GetEdge(joinedId).StartVertex != firstMouth || result.GetEdge(joinedId).EndVertex != lastMouth ||
                !ReferenceEquals(result.GetEdge(mappedExterior).Curve, GetEdge(exteriorId).Curve) ||
                !ReferenceEquals(result.GetFace(cap).NurbsForm, GetFace(cap).NurbsForm) ||
                !ReferenceEquals(result.GetFace(wall).NurbsForm, GetFace(wall).NurbsForm) ||
                !result.TryReadChamferNotchOwners(joinedId, cap, out _, out var newOwner) || newOwner.Face != wall ||
                !result.TryBoundEdgeTrimGap(joinedId, proof, out _, cancellationToken) ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;

            prepared = new(result, mappedExterior, joinedId, cap, wall, firstMouth, lastMouth, clocks);
            return true;

            bool BuildLoop(BrepLoopId id, int[] slots, BSplineCurve[] sourceTrims, double limit, [NotNullWhen(true)] out BrepLoop? loop)
            {
                loop = null;
                var held = GetLoop(id);
                var backwards = held.GetTrim(slots[0]).IsReversed;
                for (var i = 0; i < slots.Length; i++)
                {
                    var here = slots[i];
                    var next = i == 0 ? here : (slots[i - 1] + (backwards ? held.TrimCount - 1 : 1)) % held.TrimCount;
                    if (here != next || held.GetTrim(here).IsReversed != backwards)
                        return false;
                }
                if (!TryJoinCurve(sourceTrims, limit, out var joinedTrim))
                    return false;

                var replace = backwards ? slots[^1] : slots[0];
                var trims = new List<BrepTrim>(held.TrimCount - slots.Length + 1);
                for (var i = 0; i < held.TrimCount; i++)
                    if (i == replace)
                        trims.Add(held.GetTrim(i) with { Edge = selected[0], ParameterCurve = joinedTrim });
                    else if (!slots.Contains(i))
                        trims.Add(held.GetTrim(i));
                loop = new(trims.ToArray(), held.Vertex);
                return true;
            }

            bool TryJoinCurve(BSplineCurve[] pieces, double limit, [NotNullWhen(true)] out BSplineCurve? curve)
            {
                // BSplineCurve.Join keeps existing knots at exactly adjacent domains and reconciles homogeneous weights.
                curve = BSplineCurve.Join(Array.ConvertAll(pieces, piece => new BSplineJoinSegment(piece)));
                if (curve is null || !new ParameterInterval(clocks[0].Min, clocks[^1].Max).HasSameBounds(curve.DomainStart, curve.DomainEnd))
                    return false;
                for (var i = 0; i < pieces.Length; i++)
                {
                    var range = clocks[i];
                    foreach (var knot in pieces[i].Knots)
                        if (!curve.Knots.Contains(knot))
                            return false;
                    if (!CurveGapQueries.TryProveSplineCorrespondence(pieces[i], curve, range, limit, cancellationToken, out _))
                        return false;
                }
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadChamferNotchOwners(BrepEdgeId edge, BrepFaceId cap, out BrepEdgeUseReference first, out BrepEdgeUseReference second)
    {
        first = second = default;
        if (GetRadialEdgeUses(edge) is not [var a, var b] || (a.Face == cap) == (b.Face == cap))
            return false;
        (first, second) = a.Face == cap ? (a, b) : (b, a);
        return true;
    }

    private bool TryReadChamferNotchTrim(BrepLoopId loop, BrepEdgeUseReference use, ParameterInterval range,
        [NotNullWhen(true)] out BSplineCurve? spline)
    {
        spline = null;
        var trim = GetLoop(loop).GetTrim(use.TrimIndex).ParameterCurve;
        if (!range.HasSameBounds(trim.DomainStart, trim.DomainEnd))
            return false;
        spline = BrepCurveGeometry.ReadExactAffineSpline(trim, range);
        return spline is not null && range.HasSameBounds(spline.DomainStart, spline.DomainEnd);
    }

    private static bool TryReadChamferNotchCircle(BrepEdge edge, out Circle3d circle)
    {
        circle = edge.CurveLabel switch { Circle3d complete => complete, CircularArc3d arc => arc.Circle, _ => default };
        return circle.Radius > 0;
    }

    private static bool SameChamferNotchCircle(Circle3d one, Circle3d other, double proof) =>
        Math.Abs(one.Radius - other.Radius) <= proof / 64 && one.Center.OffsetFrom(other.Center).Length <= proof / 64 &&
        one.Frame.ZAxis.Cross(other.Frame.ZAxis).Length <= 7.105427357601002e-15;
}
