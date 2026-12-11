// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the wall rolled on by the cutter in blend/fillet_executive/session/keep_features.rs.

namespace TedToolkit.Geometry;

internal static class CrossBoreRimRound
{
    internal static Brep? TryCreate(Brep body, BrepEdgeRound round, CancellationToken token)
    {
        if (body.Faces.Length != 4 || body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid ||
            body.GetEdge(round.Edge) is not { StartVertex: { } vertex, EndVertex: { } end, MassAttribute: null } old ||
            vertex != end || body.GetRadialEdgeUses(round.Edge) is not [var stockUse, var boreUse]) return null;
        if (stockUse.LoopIndex == 0) (stockUse, boreUse) = (boreUse, stockUse);
        var stock = body.GetFace(stockUse.Face);
        var bore = body.GetFace(boreUse.Face);
        if (stockUse.LoopIndex <= 0 || boreUse.LoopIndex != 0 || stock.Loops.Length != 3 || bore.Loops.Length != 1 ||
            stock.FirstSideIsReversed || !bore.FirstSideIsReversed ||
            stock.SurfaceLabel is not CylinderFaceLabel outer || bore.SurfaceLabel is not CylinderFaceLabel hole ||
            stock.MassAttribute.HasValue || bore.MassAttribute.HasValue || body.GetVertex(vertex).MassAttribute.HasValue)
            return null;
        var holeId = stock.Loops[stockUse.LoopIndex];
        var wallId = bore.Loops[0];
        var wall = body.GetLoop(wallId);
        if (body.GetLoop(holeId).Edges is not [var edgeOnStock] || edgeOnStock.IsReversed ||
            wall.GetTrim(boreUse.TrimIndex).IsReversed || wall.Edges.Length != wall.TrimCount) return null;
        var allEdges = body.Edges.ToArray();
        var others = Enumerable.Range(0, allEdges.Length).Where(i => i != round.Edge.Index &&
            (allEdges[i].StartVertex == vertex || allEdges[i].EndVertex == vertex)).ToArray();
        if (others is not [var lineIndex] || allEdges[lineIndex] is not
            { Curve: LineSegment3d, StartVertex: { } from, EndVertex: { } to, MassAttribute: null } seam || from == to ||
            body.GetRadialEdgeUses(new(lineIndex)) is not [var seamA, var seamB] || seamA.Face != boreUse.Face ||
            seamB.Face != boreUse.Face || seamA.LoopIndex != 0 || seamB.LoopIndex != 0 ||
            seamA.IsUpper == seamB.IsUpper) return null;
        var tol = body.Tolerance;
        var level = outer.Frame.ToLocal(hole.Frame.Origin);
        var start = body.GetVertex(vertex).Point;
        var local = outer.Frame.ToLocal(start);
        if (Math.Abs(local.X - hole.Radius) > tol || Math.Abs(local.Z - level.Z) > tol || local.Y <= tol ||
            Math.Abs(double.Hypot(local.X, local.Y) - outer.Radius) > tol ||
            CrossBoreFilletSurface.Create(stock, bore, round.Radius, tol, token) is not { } blend) return null;
        var skin = blend.Skin;
        var max = skin.DomainU.End;
        var first = skin.CreateIsoCurveAtV(0);
        var second = skin.CreateIsoCurveAtV(1);
        var corner = skin.CreateIsoCurveAtU(0);
        var a = first.Evaluate(0);
        var b = second.Evaluate(0);
        var lineStart = seam.Curve.Evaluate(seam.Interval.Min);
        var lineEnd = seam.Curve.Evaluate(seam.Interval.Max);
        var along = lineEnd.OffsetFrom(lineStart);
        var t = seam.Interval.Evaluate(b.OffsetFrom(lineStart).Dot(along) / along.LengthSquared);
        if (!(t > seam.Interval.Min && t < seam.Interval.Max) || seam.Curve.Evaluate(t).OffsetFrom(b).Length > tol) return null;
        var kept = from == vertex ? new ParameterInterval(t, seam.Interval.Max) : new ParameterInterval(seam.Interval.Min, t);
        var wallTrims = Enumerable.Range(0, wall.TrimCount).Select(wall.GetTrim).ToArray();
        foreach (var use in new[] { seamA, seamB })
        {
            var trim = wallTrims[use.TrimIndex];
            var curve = trim.ParameterCurve is BoundedUvCurve src ? src.Source : trim.ParameterCurve;
            if (curve.DomainStart > kept.Min || curve.DomainEnd < kept.Max) return null;
            var p = curve.Evaluate(t);
            if (bore.Surface.Evaluate(p.X, p.Y).OffsetFrom(b).Length > tol) return null;
            wallTrims[use.TrimIndex] = trim with { ParameterCurve = new BoundedUvCurve(curve, kept) };
        }
        var nextVertex = new BrepVertexId(body.Vertices.Length);
        var nextEdge = new BrepEdgeId(allEdges.Length);
        var section = new BrepEdgeId(allEdges.Length + 1);
        var newLoop = new BrepLoopId(body.Loops.Length);
        var newFace = new BrepFaceId(body.Faces.Length);
        var ring = new ParameterInterval(0, max);
        var arc = new ParameterInterval(0, 1);
        var vertices = body.Vertices.ToArray();
        vertices[vertex.Index] = new(a) { Tolerance = tol };
        var edges = body.Edges.ToArray();
        edges[round.Edge.Index] = new(first, ring, vertex, vertex) { Tolerance = blend.Bound };
        edges[lineIndex] = seam with { StartVertex = from == vertex ? nextVertex : from,
            EndVertex = to == vertex ? nextVertex : to, Interval = kept };
        wallTrims[boreUse.TrimIndex] = new(nextEdge, null, false, blend.BoreUv);
        var loops = body.Loops.ToArray();
        loops[wallId.Index] = new(wallTrims);
        loops[holeId.Index] = new(new BrepTrim[] { new(round.Edge, null, false, blend.StockUv) });
        BrepTrim Iso(BrepEdgeId id, bool reverse, double x, double y, double u, double v, ParameterInterval range) =>
            new(id, null, reverse, new LineSegment3d(new(x, y, 0), new(u, v, 0)).ToBSplineCurve().Reparameterize(range));
        // Both longitudinal iso-trims follow the spline's own patch partition. This
        // preserves the exact clock at each change of chart during volume enclosure.
        var stations = skin.KnotsU.ToArray().Distinct().ToArray();
        double[] railKnots = [stations[0], .. stations, stations[^1]];
        BrepTrim Rail(BrepEdgeId id, bool reverse, double height) => new(id, null, reverse,
            new BSplineCurve(1, Array.ConvertAll(stations, u => new Point3d(u, height, 0)), railKnots));
        var blendLoop = new BrepLoop(new BrepTrim[] {
            Rail(round.Edge, false, 0), Iso(section, false, max, 0, max, 1, arc),
            Rail(nextEdge, true, 1), Iso(section, true, 0, 0, 0, 1, arc)
        });
        var shells = new BrepShell[body.Shells.Length];
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = body.GetShell(new(i));
            var uses = shell.Faces.ToArray();
            if (!shell.WireEdges.IsEmpty || shell.Vertex.HasValue ||
                uses.Where(u => u.Face == stockUse.Face).ToArray() is not [var outerSide] ||
                uses.Where(u => u.Face == boreUse.Face).ToArray() is not [var innerSide] ||
                innerSide.IsReversed == outerSide.IsReversed) return null;
            shells[i] = new(shell.Region, [.. uses, new(newFace, innerSide.IsReversed)]);
        }
        var result = new Brep([.. vertices, new(b) { Tolerance = tol }], [.. edges,
                new(second, ring, nextVertex, nextVertex) { Tolerance = blend.Bound }, new(corner, arc, vertex, nextVertex)],
            [.. loops, blendLoop], [.. body.Faces, new(skin, [newLoop], firstSideIsReversed: true)], shells,
            body.Regions.ToArray(), tol);
        return result.IsManifoldSolid && result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            result.CheckOutwardSolid(cancellationToken: token).IsOutward ? result : null;
    }
}
