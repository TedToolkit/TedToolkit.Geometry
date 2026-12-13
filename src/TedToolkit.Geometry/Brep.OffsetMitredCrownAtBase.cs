// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the wall-consumption transition in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryOffsetMitredCrownAtBase(BrepFaceId selected, double distance, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        try
        {
            if (ReadMitredCrownOffsetStock(selected, tolerance, cancellationToken) is not { } stock)
                return null;
            var room = Math.Min(tolerance, Tolerance);
            var budget = ((RoundedInterval)Math.Max(stock.WorldScale, Math.Abs(distance)))
                .TightMultiply(CertifiedGeometry.Gamma(1024)).High;
            if (!(distance < 0 && budget > 0 && budget < room / 8))
                return null;
            // The recognized radius carries reconstruction roundoff. Bound the actual join below on the held rails.
            var stationError = ((RoundedInterval)stock.Height).TightSubtract(stock.Radius).TightAdd(distance);
            if (stationError.High < -budget)
                return TryOffsetMitredCrownBelowBase(selected, stock, distance, room, budget, cancellationToken, lineage);
            if (stationError.Magnitude > budget ||
                ReadMitredCrownBaseBoundary(selected, stock) is not { } boundary)
                return null;

            var (baseFace, rails, corners) = boundary;
            var displacement = stock.Frame.ZAxis.Scale(-distance);
            var move = new Transform3d(displacement.AsPoint(), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
            var vertices = (BrepVertex[])_vertices.Clone();
            foreach (var (tangent, corner) in corners)
            {
                // Stationary base vertices own the join. Only represented coordinate roundoff is eligible.
                if (GetVertex(tangent).MassAttribute is not null ||
                    !CurveGapQueries.TryBoundPointDistance(MapPoint(move, GetVertex(tangent).Point), GetVertex(corner).Point,
                        out var gap) || gap > budget)
                    return null;
            }
            for (var i = 0; i < vertices.Length; i++)
                if (stock.VertexLayer[i] == 0)
                    vertices[i] = vertices[i] with { Point = MapPoint(move, vertices[i].Point) };

            var edges = (BrepEdge[])_edges.Clone();
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = edges[i];
                var first = edge.StartVertex!.Value;
                var last = edge.EndVertex!.Value;
                if (stock.VertexLayer[first.Index] == 2 || stock.VertexLayer[last.Index] == 2)
                {
                    if (edge.MassAttribute is not null)
                        return null;
                    continue;
                }
                var label = MapEdgeLabel(edge.CurveLabel, move);
                if (edge.CurveLabel is not null && label is null)
                    return null;
                edges[i] = (edge with
                {
                    Curve = MapCurve(edge.Curve, move),
                    CurveLabel = label,
                    StartVertex = corners.GetValueOrDefault(first, first),
                    EndVertex = corners.GetValueOrDefault(last, last),
                }).WithNativeCarrier(edge.IsNativeBareLine, MapNativeLineBasis(edge.NativeLineBasis, move));
            }

            var faces = (BrepFace[])_faces.Clone();
            faces[selected.Index] = MapFace(faces[selected.Index], move, reverse: false);
            foreach (var round in stock.Rounds)
            {
                var before = faces[round.Index];
                var moved = MapFace(before, move, reverse: false);
                if (before.SurfaceLabel is not CylinderFaceLabel old || moved.SurfaceLabel is not CylinderFaceLabel current ||
                    old.Radius != current.Radius)
                    return null;
                faces[round.Index] = moved;
            }
            foreach (var point in faces[selected.Index].Surface.ControlPoints)
                if (ToMitredBottomLocal(stock.Frame, point).Z.TightAdd(distance).Magnitude > budget)
                    return null;

            return AssembleMitredCrownBase(stock, baseFace, rails, vertices, edges, (BrepLoop[])_loops.Clone(), faces,
                room, budget, cancellationToken, lineage);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private (BrepFaceId Base, Dictionary<BrepEdgeId, BrepEdgeId> Rails, Dictionary<BrepVertexId, BrepVertexId> Corners)?
        ReadMitredCrownBaseBoundary(BrepFaceId selected, MitredCrownOffsetStock stock)
    {
        var baseFace = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => id != selected && !stock.Rounds.Contains(id) && !stock.Sides.Contains(id));
        var rails = new Dictionary<BrepEdgeId, BrepEdgeId>();
        var corners = new Dictionary<BrepVertexId, BrepVertexId>();
        for (var index = 0; index < stock.Sides.Length; index++)
        {
            var wall = stock.Sides[index];
            var round = stock.Rounds[index];
            if (GetFace(wall).MassAttribute is not null)
                return null;
            BrepEdgeId? lower = null;
            BrepEdgeId? upper = null;
            foreach (var id in GetFaceEdgeIds(wall))
            {
                var edge = GetEdge(id);
                var first = edge.StartVertex!.Value;
                var last = edge.EndVertex!.Value;
                if (MitredBottomOtherFace(id, wall) == baseFace)
                {
                    if (lower.HasValue || stock.VertexLayer[first.Index] != 2 || stock.VertexLayer[last.Index] != 2)
                        return null;
                    lower = id;
                }
                else if (MitredBottomOtherFace(id, wall) == round)
                {
                    if (upper.HasValue || stock.VertexLayer[first.Index] != 1 || stock.VertexLayer[last.Index] != 1)
                        return null;
                    upper = id;
                }
                else
                {
                    if (stock.VertexLayer[first.Index] == 2)
                        (first, last) = (last, first);
                    if (stock.VertexLayer[first.Index] != 1 || stock.VertexLayer[last.Index] != 2 ||
                        corners.TryGetValue(first, out var mapped) && mapped != last)
                        return null;
                    corners[first] = last;
                }
            }
            if (lower is not { } a || upper is not { } b || !rails.TryAdd(a, b))
                return null;
        }
        return corners.Count == 4 && corners.Values.Distinct().Count() == 4 && rails.Values.Distinct().Count() == 4
            ? (baseFace, rails, corners) : null;
    }

    private Brep? AssembleMitredCrownBase(MitredCrownOffsetStock stock, BrepFaceId baseFace,
        Dictionary<BrepEdgeId, BrepEdgeId> rails, BrepVertex[] vertices, BrepEdge[] edges, BrepLoop[] loops, BrepFace[] faces,
        double room, double budget, CancellationToken cancellationToken, SupportOffsetLineage? lineage,
        IReadOnlyDictionary<BrepEdgeId, BSplineCurve2d>? clippedGuides = null)
    {
        var original = GetFace(baseFace);
        if (original.Plane is not { } plane)
            return null;
        var domain = original.ModeledDomain ?? original.NurbsForm.ActiveSurfaceBounds;
        var baseLoop = original.Loops[0];
        var oldLoop = GetLoop(baseLoop);
        var endTrims = new BrepTrim[4];
        var authored = _authoredRadialUses is null ? null : (BrepEdgeUseReference[]?[])_authoredRadialUses.Clone();
        for (var i = 0; i < endTrims.Length; i++)
        {
            var trim = oldLoop.GetTrim(i);
            if (trim.Edge is not { } id || !rails.TryGetValue(id, out var railId))
                return null;
            var old = GetEdge(id);
            var rail = edges[railId.Index];
            var same = old.StartVertex == rail.StartVertex && old.EndVertex == rail.EndVertex;
            if (!same && (old.StartVertex != rail.EndVertex || old.EndVertex != rail.StartVertex))
                return null;
            if (BrepCurveGeometry.ReadExactAffineSpline(rail.Curve, rail.Interval) is not { } spatial)
                return null;
            BSplineCurve2d guide;
            if (clippedGuides is null)
            {
                if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, old.Interval) is not
                        { ControlPoints: [var first, var last] } baseGuide || !IsAffineBooleanEdge(baseGuide))
                    return null;
                if (!same)
                    (first, last) = (last, first);
                var (min, max) = (rail.Interval.Min, rail.Interval.Max);
                guide = new(1, [new(first.X, first.Y), new(last.X, last.Y)], [min, min, max, max]);
            }
            else
            {
                if (!clippedGuides.TryGetValue(railId, out var clipped))
                    return null;
                guide = clipped;
            }
            if (!TryBoundMitredBottomPlanarRail(spatial, guide, plane, domain, rail.Interval, out var gap) || gap > budget)
                return null;
            var reversed = same ? trim.IsReversed : !trim.IsReversed;
            endTrims[i] = trim with { Edge = railId, IsReversed = reversed, ParameterCurve = guide };
            if (authored?[railId.Index] is { } cycle)
            {
                if (cycle.Length != 2 || cycle.Count(use => stock.Sides.Contains(use.Face)) != 1 ||
                    cycle.Count(use => stock.Rounds.Contains(use.Face)) != 1)
                    return null;
                authored[railId.Index] = Array.ConvertAll(cycle, use => stock.Sides.Contains(use.Face)
                    ? new BrepEdgeUseReference(baseFace, 0, i, reversed) : use);
            }
        }
        loops[baseLoop.Index] = new(endTrims);

        var keep = Enumerable.Repeat(true, faces.Length).ToArray();
        foreach (var wall in stock.Sides)
            keep[wall.Index] = false;
        var stage = new Brep(vertices, edges, loops, faces, _shells, _regions, authored, tolerance: Tolerance);
        var result = BrepStitcher.KeepFaces(stage, keep, out var edgeMap, out _, keepRadialOrder: true, keepWires: false)
            .ReanchorAuthoredRadialUses(cancellationToken);
        if ((result._faces.Length, result._edges.Length, result._vertices.Length) != (6, 12, 8) ||
            !result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0))
            return null;

        var rounds = new BrepFaceId[4];
        var roundCount = 0;
        for (var i = 0; i < result._faces.Length; i++)
            if (result._faces[i].SurfaceLabel is CylinderFaceLabel)
            {
                if (roundCount == rounds.Length)
                    return null;
                rounds[roundCount++] = new(i);
            }
        if (roundCount != rounds.Length)
            return null;
        for (var i = 0; i < result._edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = result._edges[i];
            var within = Math.Min(room, edge.Tolerance);
            if (!(within > 0) || !result.TryBoundMitredBottomLift(new(i), edge, rounds, within, out _, cancellationToken,
                    allowExactRational: true))
                return null;
        }
        if (!result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        // Cuts through the rounds create new base rails in the old tangent rail slots.
        lineage?.ReadSelection(keep, edgeMap, result._edges.Length, temporaryCapSource: null, generatedEdges: clippedGuides?.Keys);
        return result;
    }
}
