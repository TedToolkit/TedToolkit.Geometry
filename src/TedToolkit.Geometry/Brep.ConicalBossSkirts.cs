// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? AttachConicalBossSkirts(BrepFaceId wallId, BrepFaceId band, Frame3d foot, double radius,
        RoundFootprintHalf[] halves, List<BrepFaceUse> exterior, double margin, CancellationToken token)
    {
        var vertices = _vertices.ToList();
        var edges = _edges.ToList();
        var loops = _loops.ToList();
        var faces = _faces.ToList();
        var wall = GetFace(wallId);
        var domain = wall.Surface.ActiveSurfaceBounds;
        var halfRims = new List<(double Start, BrepEdgeUse Use)>[] { [], [] };
        var topVertices = new BrepVertexId?[2];
        foreach (var use in GetLoop(wall.Loops[0]).Edges)
        {
            token.ThrowIfCancellationRequested();
            var edge = GetEdge(use.Edge);
            var interval = edge.Interval;
            var first = use.ParameterCurve.Evaluate(interval.Min);
            var last = use.ParameterCurve.Evaluate(interval.Max, SplineKnotSide.Left);
            if (Math.Abs(first.Y - domain.V.Min) > 1e-10 || Math.Abs(last.Y - domain.V.Min) > 1e-10) continue;
            var a = (first.X - domain.U.Min) / domain.U.Length;
            var b = (last.X - domain.U.Min) / domain.U.Length;
            if (use.IsReversed || !(a < b) || a < -1e-10 || b > 1 + 1e-10 ||
                edge.StartVertex is not { } start || edge.EndVertex is null)
                return null;
            var i = (a + b) / 2 < .5 ? 0 : 1;
            var lo = i * .5;
            if (a < lo - 1e-10 || b > lo + .5 + 1e-10) return null;
            var chart = halves[i].Wall.ActiveSurfaceBounds;
            var from = new Point3d(chart.U.Evaluate(Math.Clamp(2 * (a - lo), 0, 1)), 0, 0);
            var to = new Point3d(chart.U.Evaluate(Math.Clamp(2 * (b - lo), 0, 1)), 0, 0);
            halfRims[i].Add((a, new(use.Edge, true, Line(from, to, interval))));
            if (Math.Abs(a - lo) <= 1e-10)
            {
                if (topVertices[i].HasValue) return null;
                topVertices[i] = start;
            }
        }
        if (topVertices is not [{ } topA, { } topB] || topA == topB) return null;
        var top = new[] { topA, topB };
        var bottom = new BrepVertexId[2];
        var seams = new BrepEdgeId[2];
        var cuts = new BrepEdgeId[2];
        var unit = new ParameterInterval(0, 1);
        for (var i = 0; i < 2; i++)
        {
            var curve = halves[i].Spatial;
            var point = curve.Evaluate(curve.DomainStart);
            var end = halves[1 - i].Spatial;
            if (point.OffsetFrom(end.Evaluate(end.DomainEnd)).Length > halves[i].Bound) return null;
            var high = GetVertex(top[i]).Point;
            var lift = high.OffsetFrom(point);
            if (!(lift.Dot(foot.ZAxis) > margin) || lift.Cross(foot.ZAxis).Length > halves[i].Bound) return null;
            bottom[i] = new(vertices.Count);
            vertices.Add(new(point) { Tolerance = halves[i].Bound });
            seams[i] = new(edges.Count);
            edges.Add(new(Line(point, high, unit), unit, bottom[i], top[i]) { Tolerance = halves[i].Bound });
        }
        for (var i = 0; i < 2; ++i)
        {
            var half = halves[i];
            var spatial = half.Spatial;
            var interval = new ParameterInterval(spatial.DomainStart, spatial.DomainEnd);
            var j = 1 - i;
            cuts[i] = new(edges.Count);
            edges.Add(new(spatial, interval, bottom[i], bottom[j]) { Tolerance = half.Bound });
            var atStart = half.WallUv.Evaluate(interval.Min);
            var atEnd = half.WallUv.Evaluate(interval.Max, SplineKnotSide.Left);
            var du = half.Wall.ActiveSurfaceBounds.U;
            var seamAtStart = Line(new(du.Min, atStart.Y, 0), new(du.Min, 0, 0), unit);
            var seamAtEnd = Line(new(du.Max, atEnd.Y, 0), new(du.Max, 0, 0), unit);
            var rim = halfRims[i].OrderByDescending(r => r.Start).Select(r => r.Use).ToArray();
            if (rim.Length == 0) return null;
            BrepEdgeUse[] boundary = [new(cuts[i], false, half.WallUv), new(seams[j], false, seamAtEnd),
                .. rim, new(seams[i], true, seamAtStart)];
            var loop = new BrepLoopId(loops.Count);
            loops.Add(new(boundary));
            exterior.Add(new(new(faces.Count), false));
            faces.Add(new(half.Wall, [loop], false, surfaceLabel: new CylinderFaceLabel(foot, radius)));
        }
        var hole = new BrepLoopId(loops.Count);
        BrepEdgeUse[] inner = exterior[band.Index].IsReversed
            ? [new(cuts[0], false, halves[0].BandUv), new(cuts[1], false, halves[1].BandUv)]
            : [new(cuts[1], true, halves[1].BandUv), new(cuts[0], true, halves[0].BandUv)];
        loops.Add(new(inner));
        faces[band.Index] = faces[band.Index].WithLoops([.. faces[band.Index].Loops, hole]);
        var inside = exterior.Select(use => use with { IsReversed = !use.IsReversed }).ToArray();
        var solid = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(),
            [new(new(0), exterior.ToArray()), new(new(1), inside)],
            [new(true, [new(0)]), new(false, [new(1)])], Tolerance);
        if (!solid.IsManifoldSolid || solid.GetMaterialCensus() != (1, 0) ||
            !solid.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !solid.CheckOutwardSolid(cancellationToken: token).IsOutward) return null;
        // The original Boolean may carry a fitted footprint edge with a recorded tolerance.
        // Its inherited and new trims must both fit that same edge clock and allowance.
        foreach (var (_, use) in halfRims.SelectMany(r => r))
        {
            var within = Math.Max(halves[0].Bound, Math.Min(GetEdge(use.Edge).Tolerance, Tolerance));
            if (!solid.TryBoundEdgeTrimGap(use.Edge, within, out _, token)) return null;
        }
        foreach (var edgeId in seams.Concat(cuts))
            if (!solid.TryBoundEdgeTrimGap(edgeId, halves[0].Bound, out _, token)) return null;
        return solid;

        static BSplineCurve Line(Point3d from, Point3d to, ParameterInterval t) =>
            new(1, [from, to], [t.Min, t.Min, t.Max, t.Max]);
    }
}
