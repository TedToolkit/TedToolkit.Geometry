// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two authored uses of the original cylinder seam in SolidCore #21416.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertCrossedCylinderNotchBlend(Brep body, BrepEdgeId guide, double size, bool chamfer,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId made)
    {
        result = null;
        made = default;
        if (!TryPrepareCrossedCylinderNotchBlend(body, guide, size, chamfer, tolerance, token, out var geometry))
            return false;
        try
        {
            if (!TrySewCrossedCylinderNotch(body, guide, geometry, tolerance, token, out var sewn))
                return false;
            result = sewn;
            made = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TrySewCrossedCylinderNotch(Brep body, BrepEdgeId guide, CylinderNotchCrossSeamGeometry geometry,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var selected = body.GetEdge(guide);
        if (selected.StartVertex is not { } leftFloor || selected.EndVertex is not { } rightFloor ||
            !body.TryReadRadialFaceSides(geometry.Floor, geometry.Wall, out var floorUse, out var wallUse, requireMaterial: true) ||
            !TryReadPlanarRoundFace(body, floorUse, tolerance, out var floor) ||
            !TryReadPlanarRoundFace(body, wallUse, tolerance, out var wall))
            return false;
        var leftWall = new BrepVertexId(body.Vertices.Length);
        var rightWall = new BrepVertexId(body.Vertices.Length + 1);
        var crossFloor = geometry.CrossesAtStart ? leftFloor : rightFloor;
        var otherFloor = geometry.CrossesAtStart ? rightFloor : leftFloor;
        var crossWall = geometry.CrossesAtStart ? leftWall : rightWall;
        var otherWall = geometry.CrossesAtStart ? rightWall : leftWall;
        var wallRail = new BrepEdgeId(body.Edges.Length);
        var lowerRib = new BrepEdgeId(body.Edges.Length + 1);
        var upperRib = geometry.ConsumedRim;
        var ordinaryRib = new BrepEdgeId(body.Edges.Length + 2);
        var face = new BrepFaceId(body.Faces.Length);
        var blendLoop = new BrepLoopId(body.Loops.Length);

        var lower = geometry.FloorToSeam;
        var upper = geometry.SeamToWall;
        var ordinary = geometry.OtherEnd;
        var junction = lower.Curve.ControlPoints[^1];
        if (junction != upper.Curve.ControlPoints[0])
            return false;
        var vertices = new BrepVertex[body.Vertices.Length + 2];
        body.Vertices.CopyTo(vertices);
        vertices[crossFloor.Index] = vertices[crossFloor.Index] with { Point = lower.Curve.ControlPoints[0] };
        vertices[otherFloor.Index] = vertices[otherFloor.Index] with { Point = ordinary.Curve.ControlPoints[0] };
        vertices[geometry.SeamVertex.Index] = vertices[geometry.SeamVertex.Index] with { Point = junction };
        vertices[crossWall.Index] = new(upper.Curve.ControlPoints[^1]);
        vertices[otherWall.Index] = new(ordinary.Curve.ControlPoints[^1]);

        var surface = geometry.Blend;
        var v = surface.ActiveSurfaceBounds.V;
        var (leftLower, rightLower) = geometry.CrossesAtStart ? (lower.BlendTrim, ordinary.BlendTrim) : (ordinary.BlendTrim, lower.BlendTrim);
        var (leftUpper, rightUpper) = geometry.CrossesAtStart ? (upper.BlendTrim, ordinary.BlendTrim) : (ordinary.BlendTrim, upper.BlendTrim);
        var floorClock = new ParameterInterval(leftLower.ControlPoints[0].X, rightLower.ControlPoints[0].X);
        var wallClock = new ParameterInterval(leftUpper.ControlPoints[^1].X, rightUpper.ControlPoints[^1].X);
        var floorCurve = surface.CreateIsoCurveAtV(v.Min, floorClock);
        var wallCurve = surface.CreateIsoCurveAtV(v.Max, wallClock);
        if (!FitsOpenRail(body, floor, floorCurve, geometry.ConsumedRim, geometry.HeldRim, tolerance) ||
            !FitsOpenRail(body, wall, wallCurve, geometry.CrossedGenerator, geometry.OtherGenerator, tolerance))
            return false;
        var edges = new BrepEdge[body.Edges.Length + 3];
        body.Edges.CopyTo(edges);
        edges[guide.Index] = NewEdge(floorCurve, leftFloor, rightFloor);
        edges[wallRail.Index] = NewEdge(wallCurve, leftWall, rightWall);
        edges[lowerRib.Index] = NewEdge(lower.Curve, crossFloor, geometry.SeamVertex);
        edges[upperRib.Index] = NewEdge(upper.Curve, geometry.SeamVertex, crossWall);
        edges[ordinaryRib.Index] = NewEdge(ordinary.Curve, otherFloor, otherWall);

        Dictionary<BrepEdgeId, ParameterInterval> retained = new()
        {
            [geometry.Seam] = geometry.SeamClock,
            [geometry.HeldRim] = geometry.HeldRimClock,
            [geometry.CrossedGenerator] = geometry.CrossedGeneratorClock,
            [geometry.OtherGenerator] = geometry.OtherGeneratorClock,
        };
        if (!Keep(geometry.Seam, geometry.SeamVertex, geometry.SeamVertex) ||
            !Keep(geometry.HeldRim, geometry.SeamVertex, crossFloor) ||
            !Keep(geometry.CrossedGenerator, crossFloor, crossWall) || !Keep(geometry.OtherGenerator, otherFloor, otherWall))
            return false;

        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        if (!RewritePlane(floor, guide, removeRim: true) || !RewritePlane(wall, wallRail, removeRim: false) || !RewriteCylinder())
            return false;
        var blendUses = new List<BrepEdgeUse>(5) { new(guide, false, RailTrim(floorClock, v.Min)) };
        AddEnd(blendUses, crossed: !geometry.CrossesAtStart, reversed: false);
        blendUses.Add(new(wallRail, true, RailTrim(wallClock, v.Max)));
        AddEnd(blendUses, crossed: geometry.CrossesAtStart, reversed: true);
        loops[blendLoop.Index] = new(blendUses.ToArray());

        var shells = body.Shells.ToArray();
        bool? orientation = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reverse = !Direction(shell, floor.Id, floor.Loop, guide);
            if (Direction(shell, wall.Id, wall.Loop, wallRail) != reverse)
                return false;
            foreach (var use in blendUses.Skip(1).Where(use => use.Edge != wallRail))
                if (Direction(shell, geometry.Cylinder, geometry.CylinderLoop, use.Edge) == (reverse ^ use.IsReversed))
                    return false;
            if (!body.GetRegion(shell.Region).IsVoid)
            {
                if (orientation.HasValue)
                    return false;
                orientation = reverse;
            }
            shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(face, reverse)], shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (orientation is not { } material)
            return false;
        var faces = new BrepFace[body.Faces.Length + 1];
        body.Faces.CopyTo(faces);
        faces[face.Index] = new(surface, [blendLoop], material, surfaceLabel: geometry.Label);

        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (id == guide || id == upperRib || body.GetAuthoredRadialUses(i) is not { } ordered)
                continue;
            radial[i] = Array.ConvertAll(ordered, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var index = Enumerable.Range(0, loop.TrimCount).Single(j => loop.GetTrim(j) is { } trim &&
                    trim.Edge == id && trim.IsReversed == use.IsUpper);
                return use with { TrimIndex = index };
            });
        }
        var regions = body.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        var originalCylinder = body.GetFace(geometry.Cylinder).Surface;
        var roundoff = Math.Min(tolerance / 64, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
            Math.Max(1, originalCylinder.GetControlNetBounds().Size.Length)));
        if (!TryCoverTaperedWedgeRoundoff(candidate, [leftFloor, rightFloor, leftWall, rightWall, geometry.SeamVertex], roundoff,
                out var covered))
            return false;
        foreach (var id in new[] { leftFloor, rightFloor, geometry.SeamVertex })
            covered[id.Index] = covered[id.Index] with { Tolerance = Math.Max(covered[id.Index].Tolerance, body.GetVertex(id).Tolerance) };
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        foreach (var id in retained.Keys.Concat([guide, wallRail, lowerRib, upperRib, ordinaryRib]))
            if (!Lift(candidate, id))
                return false;
        if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        return true;

        bool Keep(BrepEdgeId id, BrepVertexId prior, BrepVertexId next)
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex != prior && edge.EndVertex != prior)
                return false;
            edges[id.Index] = (edge with
            {
                Interval = retained[id],
                StartVertex = edge.StartVertex == prior ? next : edge.StartVertex,
                EndVertex = edge.EndVertex == prior ? next : edge.EndVertex,
            }).WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
            return true;
        }

        bool RewritePlane(PlanarTaperFace owner, BrepEdgeId rail, bool removeRim)
        {
            var old = body.GetLoop(owner.Loop);
            var uses = new List<BrepTrim>(old.TrimCount);
            var replaced = 0;
            var consumed = 0;
            for (var i = 0; i < old.TrimCount; i++)
            {
                var trim = old.GetTrim(i);
                if (trim.Edge == guide)
                {
                    uses.Add(trim with { Edge = rail, ParameterCurve = ProjectOpenTrim(edges[rail.Index].Curve, owner) });
                    replaced++;
                }
                else if (trim.Edge == geometry.ConsumedRim)
                    consumed++;
                else
                    uses.Add(Hold(trim));
            }
            if (replaced != 1 || consumed != (removeRim ? 1 : 0))
                return false;
            loops[owner.Loop.Index] = new(uses.ToArray());
            return true;
        }

        bool RewriteCylinder()
        {
            var old = body.GetLoop(geometry.CylinderLoop);
            var uses = new List<BrepTrim>(old.TrimCount + 2);
            var consumed = 0;
            var join = 0;
            var other = 0;
            for (var i = 0; i < old.TrimCount; i++)
            {
                var original = old.GetTrim(i);
                var next = old.GetTrim((i + 1) % old.TrimCount);
                if (original.Edge is not { } id || next.Edge is not { } nextId)
                    return false;
                var edge = body.GetEdge(id);
                var (start, end) = original.IsReversed ? (edge.EndVertex, edge.StartVertex) : (edge.StartVertex, edge.EndVertex);
                if (id == geometry.ConsumedRim)
                {
                    var startsAtSeam = start == geometry.SeamVertex;
                    if (startsAtSeam ? end != crossFloor : start != crossFloor || end != geometry.SeamVertex)
                        return false;
                    var seamUse = startsAtSeam ? old.GetTrim((i + old.TrimCount - 1) % old.TrimCount) : next;
                    if (!MatchesSeamOccurrence(seamUse, upper.CylinderTrim.ControlPoints[0]))
                        return false;
                    uses.Add(new(upperRib, null, !startsAtSeam, BSplineCurve2d.FromPolynomialFit(upper.CylinderTrim)));
                    consumed++;
                }
                else
                    uses.Add(Hold(original));
                if (end == geometry.SeamVertex && (id == geometry.HeldRim && nextId == geometry.Seam ||
                    id == geometry.Seam && nextId == geometry.HeldRim))
                {
                    if (!MatchesSeamOccurrence(id == geometry.Seam ? original : next, lower.CylinderTrim.ControlPoints[^1]))
                        return false;
                    uses.Add(new(lowerRib, null, id == geometry.Seam, BSplineCurve2d.FromPolynomialFit(lower.CylinderTrim)));
                    join++;
                }
                if (end == otherFloor)
                {
                    var fromFloor = id == geometry.HeldRim && nextId == geometry.OtherGenerator;
                    if (!fromFloor && (id != geometry.OtherGenerator || nextId != geometry.HeldRim))
                        return false;
                    uses.Add(new(ordinaryRib, null, !fromFloor, BSplineCurve2d.FromPolynomialFit(ordinary.CylinderTrim)));
                    other++;
                }
            }
            if (consumed != 1 || join != 1 || other != 1)
                return false;
            loops[geometry.CylinderLoop.Index] = new(uses.ToArray());
            return true;
        }

        bool MatchesSeamOccurrence(BrepTrim use, Point3d expected) => use.Edge == geometry.Seam &&
            use.ParameterCurve is BoundedUvCurve original && original.Source.Evaluate(geometry.SeamClock.Max) == expected;

        BrepTrim Hold(BrepTrim trim)
        {
            if (trim.Edge is not { } id || !retained.TryGetValue(id, out var clock))
                return trim;
            var carrier = trim.ParameterCurve is BoundedUvCurve original ? original.Source : trim.ParameterCurve;
            return trim with { ParameterCurve = new BoundedUvCurve(carrier, clock) };
        }

        void AddEnd(List<BrepEdgeUse> uses, bool crossed, bool reversed)
        {
            if (!crossed)
            {
                uses.Add(new(ordinaryRib, reversed, BSplineCurve2d.FromPolynomialFit(ordinary.BlendTrim)));
                return;
            }
            var first = new BrepEdgeUse(lowerRib, reversed, BSplineCurve2d.FromPolynomialFit(lower.BlendTrim));
            var last = new BrepEdgeUse(upperRib, reversed, BSplineCurve2d.FromPolynomialFit(upper.BlendTrim));
            uses.Add(reversed ? last : first);
            uses.Add(reversed ? first : last);
        }

        bool Direction(BrepShell shell, BrepFaceId id, BrepLoopId loop, BrepEdgeId edge)
        {
            var use = shell.Faces.ToArray().Single(item => item.Face == id);
            var trim = loops[loop.Index].Edges.ToArray().Single(item => item.Edge == edge);
            return use.IsReversed ^ trim.IsReversed;
        }

        bool Lift(Brep candidate, BrepEdgeId id)
        {
            token.ThrowIfCancellationRequested();
            if (candidate.GetRadialEdgeUses(id) is not [var a, var b] ||
                (id == geometry.Seam ? a.Face != geometry.Cylinder || b.Face != geometry.Cylinder || a.IsUpper == b.IsUpper : a.Face == b.Face))
                return false;
            var edge = candidate.GetEdge(id);
            var spatial = edge.Curve is LineSegment3d line ? line.ToBSplineCurve() : edge.Curve;
            foreach (var use in candidate.GetRadialEdgeUses(id))
            {
                var owner = candidate.GetFace(use.Face);
                var trim = candidate.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (trim.Edge != id || trim.IsReversed != use.IsUpper ||
                    !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;
                var authored = trim.ParameterCurve is BoundedUvCurve held ? held.Source : trim.ParameterCurve;
                if (authored is LineSegment3d uv)
                    authored = uv.ToBSplineCurve();
                if (!CurveGapQueries.TryBoundLiftGapInDomain(spatial, authored, owner.Surface,
                        owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds, edge.Interval, tolerance, token, out var bound,
                        allowPolynomialTaylor: true, usePolynomialPieces: true) || !(bound <= tolerance))
                    return false;
            }
            return true;
        }

        static BSplineCurve2d RailTrim(ParameterInterval clock, double fixedV) =>
            new(1, [new(clock.Min, fixedV), new(clock.Max, fixedV)], [clock.Min, clock.Min, clock.Max, clock.Max]);

        static BrepEdge NewEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);
    }
}
