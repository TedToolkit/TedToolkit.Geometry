// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the connected chamfer at a single-branch tangent cusp in solidcore-ops/tests/blend.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertTangentCuspChamferChain(Brep source, ReadOnlySpan<BrepEdgeId> selected, double setback,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result, out IReadOnlyList<BrepFaceId> faces)
    {
        result = null;
        faces = [];
        if (!TryPrepareTangentCuspChamferGeometry(source, selected, setback, tolerance, out var geometry, token))
            return false;
        try
        {
            return TryAssembleTangentCuspChamfer(source, geometry, tolerance, token, out result, out faces);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryAssembleTangentCuspChamfer(Brep source, TangentCuspChamferGeometry shape,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result, out IReadOnlyList<BrepFaceId> added)
    {
        result = null;
        added = [];
        var vertexCount = source.Vertices.Length;
        var edgeCount = source.Edges.Length;
        var faceCount = source.Faces.Length;
        var loopCount = source.Loops.Length;
        var topA = shape.TopCorner;
        var leftA = shape.FirstJoint;
        var rightB = shape.SecondJoint;
        var tip = shape.Cusp;
        var topB = new BrepVertexId(vertexCount);
        var leftB = new BrepVertexId(vertexCount + 1);
        var rightA = new BrepVertexId(vertexCount + 2);
        var vertices = new BrepVertex[vertexCount + 3];
        source.Vertices.CopyTo(vertices);
        foreach (var id in new[] { topA, leftA, rightB })
            if (source.GetVertex(id).MassAttribute is not null)
                return false;
        vertices[topA.Index] = new(shape.Plane.First.Curve.ControlPoints[0]);
        vertices[topB.Index] = new(shape.Plane.Second.Curve.ControlPoints[0]);
        vertices[leftA.Index] = new(shape.Plane.First.Curve.ControlPoints[^1]);
        vertices[leftB.Index] = new(shape.Plane.Second.Curve.ControlPoints[^1]);
        vertices[rightA.Index] = new(shape.Conic.First.Curve.ControlPoints[^1]);
        vertices[rightB.Index] = new(shape.Conic.Second.Curve.ControlPoints[^1]);

        var edges = new BrepEdge[edgeCount + 6];
        source.Edges.CopyTo(edges);
        var lips = new[] { new BrepEdgeId(edgeCount + 3), new BrepEdgeId(edgeCount + 4), new BrepEdgeId(edgeCount + 5) };
        SetLine(lips[0], topA, topB);
        SetLine(lips[1], leftA, leftB);
        SetLine(lips[2], rightA, rightB);
        var replacements = new Dictionary<(BrepFaceId Face, BrepEdgeId Edge), BrepTrim>();
        var clips = new Dictionary<BrepEdgeId, ParameterInterval>();
        var generated = new BrepFaceId[3];
        var loops = new BrepLoop[loopCount + 3];
        var faces = new BrepFace[faceCount + 3];
        source.Loops.CopyTo(loops);
        source.Faces.CopyTo(faces);

        var patches = new BSplineSurface[3];
        if (!AddPiece(shape.Plane, 0, topA, leftA, topB, leftB, topA, lips[0], lips[1]) ||
            !AddPiece(shape.Conic, 1, leftA, rightA, leftB, rightB, leftA, lips[1], lips[2]) ||
            !AddPiece(shape.Terminal, 2, rightA, tip, rightB, tip, rightB, lips[2], null) ||
            !Shorten(shape.TopFirst, topA, topA) || !Shorten(shape.TopSecond, topA, topB) ||
            !Shorten(shape.FirstHeld, leftA, leftA) || !Shorten(shape.SecondHeld, rightB, rightB) ||
            !AffineSurfaceChart.TryCreate(source.GetFace(shape.Top).Surface, out var capChart))
            return false;

        var owners = new[] { shape.Top, shape.Plane.First.Owner, shape.Plane.Second.Owner, shape.Conic.First.Owner,
            shape.Terminal.Second.Owner };
        if (owners.Distinct().Count() != owners.Length || !ClearsUntouchedSupports())
            return false;
        foreach (var owner in owners)
        {
            token.ThrowIfCancellationRequested();
            if (!RewriteOwner(owner))
                return false;
        }

        var shells = source.Shells.ToArray();
        bool[]? materialOrientation = null;
        for (var i = 0; i < shells.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var shell = shells[i];
            var addedUses = new BrepFaceUse[3];
            var orientation = new bool[3];
            if (!AddFaceUse(0, shape.Plane, shell, addedUses, orientation) ||
                !AddFaceUse(1, shape.Conic, shell, addedUses, orientation) ||
                !AddFaceUse(2, shape.Terminal, shell, addedUses, orientation) ||
                ReadDirection(shell, shape.Top, lips[0]) == (orientation[0] ^ LoopDirection(loops[loopCount], lips[0])) ||
                (orientation[0] ^ LoopDirection(loops[loopCount], lips[1])) ==
                (orientation[1] ^ LoopDirection(loops[loopCount + 1], lips[1])) ||
                (orientation[1] ^ LoopDirection(loops[loopCount + 1], lips[2])) ==
                (orientation[2] ^ LoopDirection(loops[loopCount + 2], lips[2])))
                return false;
            if (!source.GetRegion(shell.Region).IsVoid)
            {
                if (materialOrientation is not null)
                    return false;
                materialOrientation = orientation;
            }
            shells[i] = new(shell.Region, [.. shell.Faces, .. addedUses], shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (materialOrientation is null)
            return false;
        for (var i = 0; i < generated.Length; i++)
            faces[generated[i].Index] = new(patches[i], [new(loopCount + i)], materialOrientation[i]);

        var radials = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < edgeCount; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (id == shape.Plane.Guide || id == shape.Conic.Guide || id == shape.Terminal.Guide ||
                source.GetAuthoredRadialUses(i) is not { } previous)
                continue;
            radials[i] = Array.ConvertAll(previous, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var index = Enumerable.Range(0, loop.TrimCount).Single(j => loop.GetTrim(j).Edge == id &&
                    loop.GetTrim(j).IsReversed == use.IsUpper);
                return use with { TrimIndex = index };
            });
        }

        var regions = source.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radials, tolerance: source.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [topA, topB, leftA, leftB, rightA, rightB], shape.OffsetRoundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radials, tolerance: source.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        foreach (var index in clips.Keys.Concat(replacements.Values.Select(trim => trim.Edge!.Value)).Concat(lips).Distinct())
            if (!ProveEditedEdge(candidate, index))
                return false;
        if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        added = generated;
        return true;

        bool AddPiece(TangentCuspChamferPiece piece, int index, BrepVertexId a, BrepVertexId b, BrepVertexId c, BrepVertexId d,
            BrepVertexId oldPathStart, BrepEdgeId near, BrepEdgeId? far)
        {
            token.ThrowIfCancellationRequested();
            var before = source.GetEdge(piece.Guide);
            if (before is not { MassAttribute: null, CurveLabel: null, IsNativeBareLine: null } ||
                oldPathStart != before.StartVertex && oldPathStart != before.EndVertex)
                return false;
            var second = new BrepEdgeId(edgeCount + index);
            SetRail(piece.Guide, piece.First.Curve, a, b);
            SetRail(second, piece.Second.Curve, c, d);
            var flip = before.StartVertex != oldPathStart;
            if (!StageReplacement(piece.First, piece.Guide, piece.Guide, flip) ||
                !StageReplacement(piece.Second, piece.Guide, second, flip))
                return false;

            var surface = BSplineSurface.CreateRuledBand(piece.First.Curve, piece.Second.Curve).SwapUV();
            patches[index] = surface;
            var (u0, u1) = surface.DomainU;
            var face = new BrepFaceId(faceCount + index);
            generated[index] = face;
            var end = far is { } edge
                ? Use(edge, false, new(u1, 0, 0), new(u1, 1, 0))
                : new BrepTrim(null, tip, false, new LineSegment3d(new(u1, 0, 0), new(u1, 1, 0)));
            loops[loopCount + index] = new([
                Use(piece.Guide, false, new(u0, 0, 0), new(u1, 0, 0)), end,
                Use(second, true, new(u0, 1, 0), new(u1, 1, 0)),
                Use(near, true, new(u0, 0, 0), new(u0, 1, 0))
            ]);
            return true;
        }

        bool ClearsUntouchedSupports()
        {
            var solid = source.Shells.ToArray().Single(shell => !source.GetRegion(shell.Region).IsVoid);
            var touchedAtTip = false;
            foreach (var side in solid.Faces)
            {
                token.ThrowIfCancellationRequested();
                if (owners.Contains(side.Face))
                    continue;
                var face = source.GetFace(side.Face);
                if (face is { ProceduralBlend: not null } or { ProceduralSweep: not null } or { DraftedSurface: not null } ||
                    !AffineSurfaceChart.TryCreate(face.Surface, out var chart))
                    return false;
                // The material-side use faces into the region. Its opposite use
                // supplies the exterior normal of the held support halfspace.
                var normal = side.IsReversed ? chart.Frame.ZAxis : chart.Frame.ZAxis.Scale(-1);
                var coordinate = normal switch
                {
                    { X: 1 or -1, Y: 0, Z: 0 } => 0,
                    { X: 0, Y: 1 or -1, Z: 0 } => 1,
                    { X: 0, Y: 0, Z: 1 or -1 } => 2,
                    _ => -1,
                };
                if (coordinate < 0)
                    return false;
                var level = Projection(chart.Frame.Origin);
                foreach (var point in face.Surface.ControlPoints)
                    if (Projection(point) != level)
                        return false;
                var atTip = source.GetFaceEdgeIds(side.Face).Any(id =>
                {
                    var edge = source.GetEdge(id);
                    return edge.StartVertex == tip || edge.EndVertex == tip;
                });
                if (atTip && (touchedAtTip || Projection(vertices[tip.Index].Point) != level))
                    return false;
                touchedAtTip |= atTip;

                // Positive weights keep the entire generated patch in these actual
                // material halfspaces. Only the old right-wall tip may be shared.
                for (var i = 0; i < patches.Length; i++)
                {
                    var patch = patches[i];
                    foreach (var weight in patch.Weights)
                        if (!(weight > 0))
                            return false;
                    var ceiling = atTip && i == 2 ? level : level - tolerance / 8;
                    foreach (var point in patch.ControlPoints)
                        if (!(Projection(point) <= ceiling))
                            return false;
                }
                if (atTip && (!ReachesPlaneOnlyAtTip(shape.Terminal.First.Curve) ||
                              !ReachesPlaneOnlyAtTip(shape.Terminal.Second.Curve)))
                    return false;

                double Projection(Point3d point) => coordinate switch
                {
                    0 => normal.X * point.X,
                    1 => normal.Y * point.Y,
                    _ => normal.Z * point.Z,
                };

                bool ReachesPlaneOnlyAtTip(BSplineCurve rail)
                {
                    foreach (var span in rail.GetBezierSpans())
                    {
                        var interior = false;
                        foreach (var point in span.ControlPoints)
                            interior |= Projection(point) < level;
                        if (!interior || Projection(span.ControlPoints[0]) >= level ||
                            span.DomainEnd != rail.DomainEnd && Projection(span.ControlPoints[^1]) >= level)
                            return false;
                    }
                    return true;
                }
            }
            return touchedAtTip;
        }

        bool StageReplacement(TangentCuspChamferRail rail, BrepEdgeId old, BrepEdgeId edge, bool flip)
        {
            var occurrences = source.GetRadialEdgeUses(old).ToArray().Where(use => use.Face == rail.Owner).ToArray();
            if (occurrences is not [var occurrence] || !rail.Parameters.Weights.IsEmpty)
                return false;
            var uv = BSplineCurve2d.FromPolynomialFit(rail.Parameters);
            return replacements.TryAdd((rail.Owner, old), new BrepTrim(edge, null, occurrence.IsUpper ^ flip, uv));
        }

        bool Shorten(BrepEdgeId id, BrepVertexId old, BrepVertexId placed)
        {
            var edge = source.GetEdge(id);
            var atStart = edge.StartVertex == old;
            if (!atStart && edge.EndVertex != old)
                return false;
            var points = BrepCurveGeometry.SolvePoint(edge, vertices[placed.Index].Point,
                new(CurvePointQuery.Intersect, shape.OffsetRoundoff));
            if (points is not [var hit] || hit.Parameters.Length != 0 ||
                !(edge.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < edge.Interval.Max))
                return false;
            var cut = atStart ? new ParameterInterval(hit.Parameters.Min, edge.Interval.Max) :
                new ParameterInterval(edge.Interval.Min, hit.Parameters.Min);
            var kept = edge with
            {
                StartVertex = atStart ? placed : edge.StartVertex,
                EndVertex = atStart ? edge.EndVertex : placed,
                Interval = cut,
            };
            edges[id.Index] = kept.WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
            return clips.TryAdd(id, cut);
        }

        bool RewriteOwner(BrepFaceId owner)
        {
            if (source.GetFace(owner).Loops is not [var id])
                return false;
            var original = source.GetLoop(id);
            var trims = new List<BrepTrim>(original.TrimCount + 1);
            for (var i = 0; i < original.TrimCount; i++)
            {
                var trim = original.GetTrim(i);
                if (trim.Edge is not { } edgeId)
                    return false;
                if (replacements.TryGetValue((owner, edgeId), out var nextTrim))
                    trims.Add(nextTrim);
                else if (clips.TryGetValue(edgeId, out var cut))
                {
                    var authored = trim.ParameterCurve is BoundedUvCurve interval ? interval.Source : trim.ParameterCurve;
                    trims.Add(trim with { ParameterCurve = new BoundedUvCurve(authored, cut) });
                }
                else
                    trims.Add(trim);
            }
            var insertion = -1;
            for (var i = 0; i < trims.Count; i++)
            {
                var tail = Endpoint(trims[i], tail: true);
                var head = Endpoint(trims[(i + 1) % trims.Count], tail: false);
                if (tail == head)
                    continue;
                if (owner != shape.Top || insertion >= 0 ||
                    (tail != topA || head != topB) && (tail != topB || head != topA))
                    return false;
                insertion = i + 1;
                var a = capChart.ParametersOf(vertices[topA.Index].Point);
                var b = capChart.ParametersOf(vertices[topB.Index].Point);
                trims.Insert(insertion, Use(lips[0], tail == topB, new(a.X, a.Y, 0), new(b.X, b.Y, 0)));
            }
            if ((owner == shape.Top) != (insertion >= 0))
                return false;
            loops[id.Index] = new(trims.ToArray());
            return true;
        }

        bool AddFaceUse(int index, TangentCuspChamferPiece piece, BrepShell shell,
            BrepFaceUse[] newUses, bool[] orientation)
        {
            var patchLoop = loops[loopCount + index];
            var reversed = ReadDirection(shell, piece.First.Owner, piece.Guide) == LoopDirection(patchLoop, piece.Guide);
            var second = new BrepEdgeId(edgeCount + index);
            if (ReadDirection(shell, piece.Second.Owner, second) == (reversed ^ LoopDirection(patchLoop, second)))
                return false;
            orientation[index] = reversed;
            newUses[index] = new(generated[index], reversed);
            return true;
        }

        bool ReadDirection(BrepShell shell, BrepFaceId owner, BrepEdgeId edge)
        {
            var side = shell.Faces.ToArray().Single(use => use.Face == owner);
            var loop = loops[source.GetFace(owner).Loops[0].Index];
            return side.IsReversed ^ LoopDirection(loop, edge);
        }

        static bool LoopDirection(BrepLoop loop, BrepEdgeId id) => loop.Edges.ToArray().Single(use => use.Edge == id).IsReversed;

        BrepVertexId? Endpoint(BrepTrim trim, bool tail)
        {
            var edge = edges[trim.Edge!.Value.Index];
            return tail ^ trim.IsReversed ? edge.EndVertex : edge.StartVertex;
        }

        void SetRail(BrepEdgeId id, BSplineCurve curve, BrepVertexId start, BrepVertexId end) =>
            edges[id.Index] = new(curve, new(curve.DomainStart, curve.DomainEnd), start, end);

        void SetLine(BrepEdgeId id, BrepVertexId start, BrepVertexId end) =>
            SetRail(id, new BSplineCurve(1, [vertices[start.Index].Point, vertices[end.Index].Point], [0, 0, 1, 1]), start, end);

        BrepTrim Use(BrepEdgeId id, bool reversed, Point3d a, Point3d b)
        {
            var interval = edges[id.Index].Interval;
            return new(id, null, reversed, new BSplineCurve2d(1, [new(a.X, a.Y), new(b.X, b.Y)],
                [interval.Min, interval.Min, interval.Max, interval.Max]));
        }

        bool ProveEditedEdge(Brep model, BrepEdgeId id)
        {
            token.ThrowIfCancellationRequested();
            var uses = model.GetRadialEdgeUses(id);
            var edge = model.GetEdge(id);
            if (uses is not [var a, var b] || a.Face == b.Face)
                return false;
            foreach (var use in uses)
            {
                var owner = model.GetFace(use.Face);
                var trim = model.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
                if (trim.Edge != id || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } uv ||
                    !edge.Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd))
                    return false;
                var authored = uv is BoundedUvCurve bounded ? bounded.Source : uv;
                var curve = edge.Curve is LineSegment3d line ? line.ToBSplineCurve() : edge.Curve;
                if (authored is LineSegment3d segment)
                    authored = segment.ToBSplineCurve();
                if (!CurveGapQueries.TryBoundLiftGapInDomain(curve, authored, owner.Surface, domain, edge.Interval,
                        tolerance, token, out _, allowPolynomialTaylor: true, usePolynomialPieces: true))
                    return false;
            }
            return true;
        }
    }
}
