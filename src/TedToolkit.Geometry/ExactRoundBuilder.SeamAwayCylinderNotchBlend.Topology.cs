// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the shared cylinder loop of solidcore-ops/tests/blend.rs (#21416).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TrySewSeamAwayNotchRibs(Brep body, BrepEdgeId guide, PlanarTaperFace floor, PlanarTaperFace wall,
        CylinderNotchRib near, CylinderNotchRib far, BSplineSurface surface, CylinderFaceLabel? label, double tolerance,
        double roundoff, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var railB = new BrepEdgeId(body.Edges.Length);
        var ribA = new BrepEdgeId(body.Edges.Length + 1);
        var ribB = new BrepEdgeId(body.Edges.Length + 2);
        var faceId = new BrepFaceId(body.Faces.Length);
        var newLoop = new BrepLoopId(body.Loops.Length);
        var wallStart = new BrepVertexId(body.Vertices.Length);
        var wallEnd = new BrepVertexId(body.Vertices.Length + 1);
        var vertices = new BrepVertex[body.Vertices.Length + 2];
        body.Vertices.CopyTo(vertices);
        vertices[near.Vertex.Index] = new(near.Curve.ControlPoints[0]) { Tolerance = body.GetVertex(near.Vertex).Tolerance };
        vertices[far.Vertex.Index] = new(far.Curve.ControlPoints[0]) { Tolerance = body.GetVertex(far.Vertex).Tolerance };
        vertices[wallStart.Index] = new(near.Curve.ControlPoints[^1]);
        vertices[wallEnd.Index] = new(far.Curve.ControlPoints[^1]);

        var edges = new BrepEdge[body.Edges.Length + 3];
        body.Edges.CopyTo(edges);
        var v = surface.ActiveSurfaceBounds.V;
        var rail1Clock = new ParameterInterval(near.BlendTrim.ControlPoints[0].X, far.BlendTrim.ControlPoints[0].X);
        var rail2Clock = new ParameterInterval(near.BlendTrim.ControlPoints[^1].X, far.BlendTrim.ControlPoints[^1].X);
        var rail1 = surface.CreateIsoCurveAtV(v.Min, rail1Clock);
        var rail2 = surface.CreateIsoCurveAtV(v.Max, rail2Clock);
        if (!FitsOpenRail(body, floor, rail1, near.Site.First, far.Site.First, tolerance) ||
            !FitsOpenRail(body, wall, rail2, near.Site.Second, far.Site.Second, tolerance))
            return false;
        edges[guide.Index] = NewEdge(rail1, near.Vertex, far.Vertex);
        edges[railB.Index] = NewEdge(rail2, wallStart, wallEnd);
        edges[ribA.Index] = NewEdge(near.Curve, near.Vertex, wallStart);
        edges[ribB.Index] = NewEdge(far.Curve, far.Vertex, wallEnd);
        Dictionary<BrepEdgeId, ParameterInterval> clipped = new()
        {
            [near.Site.First] = near.FirstClock,
            [near.Site.Second] = near.SecondClock,
        };
        if (near.Site.First == far.Site.First)
        {
            var source = body.GetEdge(near.Site.First);
            var (start, end) = (source.StartVertex, source.EndVertex);
            var low = Math.Max(near.FirstClock.Min, far.FirstClock.Min);
            var high = Math.Min(near.FirstClock.Max, far.FirstClock.Max);
            if ((start, end) != (near.Vertex, far.Vertex) && (start, end) != (far.Vertex, near.Vertex) ||
                !(source.Interval.Min < low && low < high && high < source.Interval.Max))
                return false;
            clipped[near.Site.First] = new(low, high);
        }
        else
            clipped.Add(far.Site.First, far.FirstClock);
        clipped.Add(far.Site.Second, far.SecondClock);
        Clip(near.Site.First, near.Vertex, near.Vertex);
        Clip(near.Site.Second, near.Vertex, wallStart);
        if (near.Site.First != far.Site.First)
            Clip(far.Site.First, far.Vertex, far.Vertex);
        Clip(far.Site.Second, far.Vertex, wallEnd);

        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        if (!RewritePlane(floor, guide) || !RewritePlane(wall, railB) || !RewriteCylinderLoop())
            return false;
        loops[newLoop.Index] = new(new BrepEdgeUse[]
        {
            new(guide, false, RailTrim(rail1Clock, v.Min)),
            new(ribB, false, BSplineCurve2d.FromPolynomialFit(far.BlendTrim)),
            new(railB, true, RailTrim(rail2Clock, v.Max)),
            new(ribA, true, BSplineCurve2d.FromPolynomialFit(near.BlendTrim)),
        });

        var shells = body.Shells.ToArray();
        bool? orientation = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reverse = !Direction(shell, floor.Id, floor.Loop, guide);
            if (Direction(shell, wall.Id, wall.Loop, railB) != reverse ||
                Direction(shell, near.Site.Id, near.Site.Loop, ribA) != reverse ||
                Direction(shell, far.Site.Id, far.Site.Loop, ribB) == reverse)
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
            {
                if (orientation.HasValue)
                    return false;
                orientation = reverse;
            }
            shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(faceId, reverse)], shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (orientation is not { } material)
            return false;
        var faces = new BrepFace[body.Faces.Length + 1];
        body.Faces.CopyTo(faces);
        faces[faceId.Index] = new(surface, [newLoop], material, surfaceLabel: label);

        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (i == guide.Index || body.GetAuthoredRadialUses(i) is not { } old)
                continue;
            var id = new BrepEdgeId(i);
            radial[i] = Array.ConvertAll(old, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var at = Enumerable.Range(0, loop.TrimCount).Single(j => loop.GetTrim(j) is { } trim &&
                    trim.Edge == id && trim.IsReversed == use.IsUpper);
                return use with { TrimIndex = at };
            });
        }
        var regions = body.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [near.Vertex, far.Vertex, wallStart, wallEnd], roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        foreach (var id in clipped.Keys.Concat([guide, railB, ribA, ribB]))
            if (!ProveContactLift(id))
                return false;
        if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        return true;

        void Clip(BrepEdgeId id, BrepVertexId original, BrepVertexId moved)
        {
            var edge = edges[id.Index];
            edges[id.Index] = edge with
            {
                Interval = clipped[id],
                StartVertex = edge.StartVertex == original ? moved : edge.StartVertex,
                EndVertex = edge.EndVertex == original ? moved : edge.EndVertex,
            };
        }

        bool RewritePlane(PlanarTaperFace owner, BrepEdgeId rail)
        {
            var loop = body.GetLoop(owner.Loop);
            var edits = 0;
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge == guide)
                {
                    trim = trim with { Edge = rail, ParameterCurve = ProjectOpenTrim(edges[rail.Index].Curve, owner) };
                    edits++;
                }
                else
                    trim = HoldTrim(trim);
                trims[i] = trim;
            }
            if (edits != 1)
                return false;
            loops[owner.Loop.Index] = new(trims);
            return true;
        }

        bool RewriteCylinderLoop()
        {
            var source = body.GetLoop(near.Site.Loop);
            var trims = new List<BrepTrim>(source.TrimCount + 2);
            var first = 0;
            var second = 0;
            for (var i = 0; i < source.TrimCount; i++)
            {
                var trim = source.GetTrim(i);
                if (trim.Edge is not { } id)
                    return false;
                trims.Add(HoldTrim(trim));
                var edge = body.GetEdge(id);
                var tail = trim.IsReversed ? edge.StartVertex : edge.EndVertex;
                if (tail != near.Vertex && tail != far.Vertex)
                    continue;
                var atNear = tail == near.Vertex;
                var rib = atNear ? near : far;
                var next = source.GetTrim((i + 1) % source.TrimCount);
                var forward = id == rib.Site.First && next.Edge == rib.Site.Second;
                if (!forward && (id != rib.Site.Second || next.Edge != rib.Site.First))
                    return false;
                trims.Add(new(atNear ? ribA : ribB, null, !forward, BSplineCurve2d.FromPolynomialFit(rib.CylinderTrim)));
                if (atNear)
                    first++;
                else
                    second++;
            }
            if (first != 1 || second != 1)
                return false;
            loops[near.Site.Loop.Index] = new(trims.ToArray());
            return true;
        }

        BrepTrim HoldTrim(BrepTrim trim)
        {
            if (trim.Edge is not { } id || !clipped.TryGetValue(id, out var clock))
                return trim;
            var authored = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
            return trim with { ParameterCurve = new BoundedUvCurve(authored, clock) };
        }

        bool Direction(BrepShell shell, BrepFaceId face, BrepLoopId loop, BrepEdgeId id)
        {
            var use = shell.Faces.ToArray().Single(item => item.Face == face);
            var trim = loops[loop.Index].Edges.ToArray().Single(item => item.Edge == id);
            return use.IsReversed ^ trim.IsReversed;
        }

        bool ProveContactLift(BrepEdgeId id)
        {
            token.ThrowIfCancellationRequested();
            var edge = candidate.GetEdge(id);
            if (candidate.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face)
                return false;
            foreach (var use in candidate.GetRadialEdgeUses(id))
            {
                var owner = candidate.GetFace(use.Face);
                var trim = candidate.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (trim.Edge != id || trim.IsReversed != use.IsUpper ||
                    !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;
                var authored = trim.ParameterCurve is BoundedUvCurve held ? held.Source : trim.ParameterCurve;
                var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
                if (!CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, authored, owner.Surface, domain, edge.Interval,
                        tolerance, token, out var bound, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(bound <= tolerance))
                    return false;
            }
            return true;
        }

        static BSplineCurve2d RailTrim(ParameterInterval clock, double v) =>
            new(1, [new(clock.Min, v), new(clock.Max, v)], [clock.Min, clock.Min, clock.Max, clock.Max]);

        static BrepEdge NewEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);
    }
}
