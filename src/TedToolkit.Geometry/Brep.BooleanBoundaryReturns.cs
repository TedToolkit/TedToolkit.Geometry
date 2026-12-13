// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coincident-boundary cleanup and corner placement in boolean/merge/p1.rs.

namespace TedToolkit.Geometry;

internal static class BooleanBoundaryReturns
{
    internal static Brep Repair(Brep body, CancellationToken token)
    {
        if (!body.IsManifoldSolid) return body;
        try
        {
            return RepairCapReturns(body, token);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            // A chart or curve the local proof cannot read keeps its assembled boundary.
            return body;
        }
    }

    private static Brep RepairCapReturns(Brep body, CancellationToken token)
    {
        var result = body;
        var blendFaces = new HashSet<BrepFaceId>();
        for (var i = 0; i < body.Faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var face = result.GetFace(new(i));
            if (face.Plane is null || face.Loops.Length != 1) continue;
            var loopId = face.Loops[0];
            var loop = result.GetLoop(loopId);
            for (var j = 0; loop.TrimCount > 3 && j < loop.TrimCount; j++)
            {
                var k = (j + 1) % loop.TrimCount;
                var trim = loop.GetTrim(j);
                var next = loop.GetTrim(k);
                if (trim.Edge is not { } first || next.Edge is not { } second || first == second) continue;
                var a = result.GetEdge(first);
                var b = result.GetEdge(second);
                Brep? repaired = null;
                if (a.Curve is (LineSegment3d or BSplineCurve { Degree: 2 }) && b.Curve is BSplineCurve { Degree: 3 })
                    repaired = TransferReturn(result, new(i), loopId, j, k, first, a, second, b, token);
                else if (b.Curve is (LineSegment3d or BSplineCurve { Degree: 2 }) && a.Curve is BSplineCurve { Degree: 3 })
                    repaired = TransferReturn(result, new(i), loopId, k, j, second, b, first, a, token);
                if (repaired is null) continue;
                var section = a.Curve is BSplineCurve { Degree: 3 } ? first : second;
                foreach (var use in result.GetRadialEdgeUses(section))
                    if (result.GetFace(use.Face).ProceduralBlend is not null) blendFaces.Add(use.Face);
                result = repaired;
                loop = result.GetLoop(loopId);
                j = -1;
            }
        }
        return blendFaces.Count == 0 ? result : ReanchorSeparatedTerminal(result, blendFaces, token);
    }

    private static Brep? TransferReturn(Brep body, BrepFaceId cap, BrepLoopId loopId, int lineSlot, int returnSlot,
        BrepEdgeId longId, BrepEdge line, BrepEdgeId shortId, BrepEdge back, CancellationToken token)
    {
        if (line.StartVertex is not { } ls || line.EndVertex is not { } le || ls == le ||
            back.StartVertex is not { } bs || back.EndVertex is not { } be || bs == be ||
            line.MassAttribute.HasValue || back.MassAttribute.HasValue ||
            body.GetRadialEdgeUses(longId) is not [var lu, var lv] || body.GetRadialEdgeUses(shortId) is not [var bu, var bv])
            return null;
        var commonStart = ls == bs || ls == be;
        var commonEnd = le == bs || le == be;
        if (commonStart == commonEnd) return null;
        var tip = commonStart ? ls : le;
        var cut = bs == tip ? be : bs;
        var neighbor = lu.Face == cap ? lv : lu;
        var round = bu.Face == cap ? bv : bu;
        if (neighbor.Face == cap || round.Face == cap || neighbor.Face == round.Face ||
            body.GetFace(neighbor.Face).Plane is not { } wall || body.GetFace(cap).Plane is not { } plane ||
            !BooleanCapCleanupPair.ShareExactPlane(plane, wall) || body.GetFace(round.Face).ProceduralBlend is null) return null;
        var shell = body.GetLoop(loopId);
        var capUse = shell.GetTrim(lineSlot);
        var capBack = shell.GetTrim(returnSlot);
        var endsAtTip = (capUse.IsReversed ? ls : le) == tip;
        if ((endsAtTip ? (lineSlot + 1) % shell.TrimCount != returnSlot : (returnSlot + 1) % shell.TrimCount != lineSlot) ||
            (endsAtTip ? (capBack.IsReversed ? be : bs) : (capBack.IsReversed ? bs : be)) != tip) return null;
        var budget = Math.Min(line.Tolerance, back.Tolerance) / 10;
        if (!(budget > 0)) return null;
        var endpoint = body.GetVertex(cut).Point;
        var t = double.NaN;
        if (line.Curve is LineSegment3d)
        {
            var start = line.Curve.Evaluate(line.Interval.Min);
            var delta = line.Curve.Evaluate(line.Interval.Max).OffsetFrom(start);
            t = line.Interval.Evaluate(endpoint.OffsetFrom(start).Dot(delta) / delta.LengthSquared);
        }
        else if (line.Curve is BSplineCurve conic)
        {
            var trimmed = conic.Extract(line.Interval);
            if (trimmed.SearchClosestPointFrom(endpoint, commonStart ? line.Interval.Min : line.Interval.Max,
                    Math.Min(1e-10, budget / 16), 1e-10).Best is not { } hit) return null;
            t = hit.Parameters.Min;
        }
        if (!(t > line.Interval.Min && t < line.Interval.Max &&
            line.Curve.Evaluate(t).OffsetFrom(endpoint).Length <= budget &&
            line.Curve.Evaluate(line.Interval.Min).OffsetFrom(endpoint).Length > 8 * budget &&
            line.Curve.Evaluate(line.Interval.Max).OffsetFrom(endpoint).Length > 8 * budget)) return null;
        var source = ((BSplineCurve)back.Curve).Extract(back.Interval);
        var controls = source.ControlPoints.ToArray();
        var transfer = commonStart ? new ParameterInterval(line.Interval.Min, t) : new ParameterInterval(t, line.Interval.Max);
        // Both ends and every corresponding station of the returning section have to
        // lie on the part of the older boundary that is transferred to the blend.
        if (source.Knots.ToArray().GroupBy(k => k).Any(g => g.Key > source.DomainStart && g.Key < source.DomainEnd &&
                g.Count() > source.Degree) ||
            !line.Curve.TryBoundCorrespondenceGap(transfer, source, back.Interval, out var deviation,
                reverseSecond: commonStart != (bs == tip), cancellationToken: token) || !(deviation <= budget)) return null;
        var kept = commonStart ? new ParameterInterval(t, line.Interval.Max) : new ParameterInterval(line.Interval.Min, t);
        var inner = body.GetLoop(body.GetFace(neighbor.Face).Loops[neighbor.LoopIndex]);
        var sideUse = inner.GetTrim(neighbor.TrimIndex);
        var neighborEndsAtTip = (sideUse.IsReversed ? ls : le) == tip;
        var uv = BSplineCurve.FromControlNet(source.Degree, Array.ConvertAll(controls, point =>
        {
            var p = wall.GetParameters(point);
            return new Point3d(p.X, p.Y, 0);
        }), source.Knots, source.Weights);
        if (!source.TryBoundLiftGap(uv, body.GetFace(neighbor.Face).Surface, out var gap, back.Interval,
                resolution: budget / 16, sufficientBound: budget, cancellationToken: token) || !(gap <= budget)) return null;
        var reuse = new BrepTrim(shortId, null, neighborEndsAtTip == (bs == tip), uv);
        var capTrims = new List<BrepTrim>();
        for (var i = 0; i < shell.TrimCount; i++)
            if (i != returnSlot) capTrims.Add(i == lineSlot ? Restricted(capUse, kept) : shell.GetTrim(i));
        var adjacent = new List<BrepTrim>();
        for (var i = 0; i < inner.TrimCount; i++)
        {
            if (i != neighbor.TrimIndex) { adjacent.Add(inner.GetTrim(i)); continue; }
            if (!neighborEndsAtTip) adjacent.Add(reuse);
            adjacent.Add(Restricted(sideUse, kept));
            if (neighborEndsAtTip) adjacent.Add(reuse);
        }
        var edges = body.Edges.ToArray();
        edges[longId.Index] = line with { StartVertex = commonStart ? cut : ls, EndVertex = commonEnd ? cut : le,
            Interval = kept };
        var loops = body.Loops.ToArray();
        loops[loopId.Index] = new(capTrims.ToArray());
        loops[body.GetFace(neighbor.Face).Loops[neighbor.LoopIndex].Index] = new(adjacent.ToArray());
        var candidate = new Brep(body.Vertices.ToArray(), edges, loops, body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), body.Tolerance);
        return candidate.IsManifoldSolid && candidate.CheckBrep(BrepValidationLevel.Geometry, cancellationToken: token).IsValid ?
            candidate : null;
    }

    private static BrepTrim Restricted(BrepTrim trim, ParameterInterval interval)
    {
        var source = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
        return trim with { ParameterCurve = new BoundedUvCurve(source, interval) };
    }

    private static Brep ReanchorSeparatedTerminal(Brep body, HashSet<BrepFaceId> blendFaces, CancellationToken token)
    {
        BrepVertex[]? vertices = null;
        var edges = body.Edges.ToArray();
        var incident = new Dictionary<BrepVertexId, List<BrepEdgeId>>();
        foreach (var face in blendFaces)
        {
            token.ThrowIfCancellationRequested();
            foreach (var id in body.GetFaceEdgeIds(face))
            {
                var e = edges[id.Index];
                if (e.StartVertex is { } a) incident.TryAdd(a, []);
                if (e.EndVertex is { } b) incident.TryAdd(b, []);
            }
        }
        for (var i = 0; i < edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var e = edges[i];
            if (e.StartVertex is { } a && incident.TryGetValue(a, out var startEdges)) startEdges.Add(new(i));
            if (e.EndVertex is { } b && b != e.StartVertex && incident.TryGetValue(b, out var endEdges)) endEdges.Add(new(i));
        }
        foreach (var edge in edges)
        {
            token.ThrowIfCancellationRequested();
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b ||
                edge.Curve is not BSplineCurve spline || !(edge.Tolerance > 0) ||
                !incident.ContainsKey(a) && !incident.ContainsKey(b)) continue;
            var start = body.GetVertex(a);
            var end = body.GetVertex(b);
            if (start.MassAttribute.HasValue || end.MassAttribute.HasValue || !(start.Point.OffsetFrom(end.Point).Length < 1e-12))
                continue;
            var left = spline.Evaluate(edge.Interval.Min);
            var right = spline.Evaluate(edge.Interval.Max);
            var shiftLeft = left.OffsetFrom(start.Point).Length;
            var shiftRight = right.OffsetFrom(end.Point).Length;
            var replaceFirst = shiftLeft > 2 * edge.Tolerance && shiftRight < 1e-12;
            var replaceLast = shiftRight > 2 * edge.Tolerance && shiftLeft < 1e-12;
            if (replaceFirst == replaceLast) continue;
            var id = replaceFirst ? a : b;
            var witness = replaceFirst ? left : right;
            var source = body.GetVertex(id);
            if (!incident.TryGetValue(id, out var star) || !(witness.OffsetFrom(source.Point).Length <= source.Tolerance)) continue;
            var precise = 0;
            var valid = true;
            foreach (var edgeId in star)
            {
                token.ThrowIfCancellationRequested();
                var e = edges[edgeId.Index];
                if (e.StartVertex == e.EndVertex) { valid = false; break; }
                var site = e.StartVertex == id ? e.Interval.Min : e.Interval.Max;
                var dist = e.Curve.Evaluate(site).OffsetFrom(witness).Length;
                if (!(dist <= source.Tolerance && dist <= Math.Max(e.Tolerance, 1e-12))) { valid = false; break; }
                if (dist < 1e-12) precise++;
                foreach (var use in body.GetRadialEdgeUses(edgeId))
                {
                    var face = body.GetFace(use.Face);
                    var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    var foot = trim.ParameterCurve.Evaluate(site);
                    if (!(face.Surface.Evaluate(foot.X, foot.Y).OffsetFrom(witness).Length <= source.Tolerance))
                    {
                        valid = false;
                        break;
                    }
                }
                if (!valid) break;
            }
            if (!valid || precise < 2) continue;
            vertices ??= body.Vertices.ToArray();
            vertices[id.Index] = source with { Point = witness };
        }
        return vertices is null ? body : new Brep(vertices, edges, body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }
}
