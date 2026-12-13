// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the local rail and shared section insertion in SolidCore's blend/fillet_executive/session.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryAssembleBossRootPair(Brep body, BrepFaceId wall, BrepFaceId floor, BrepEdgeId oldSeam,
        BrepVertexId start, BrepVertexId joint, BrepVertexId end, BossRootPiece one, BossRootPiece two, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var vertices = body.Vertices.ToArray().ToList();
        var edges = body.Edges.ToArray().ToList();
        var faces = body.Faces.ToArray().ToList();
        var loops = body.Loops.ToArray().ToList();
        var firstDomain = one.Chart.ModeledDomain;
        var lastDomain = two.Chart.ModeledDomain;
        if (firstDomain.V != lastDomain.V)
            return false;
        var v = firstDomain.V;
        vertices[start.Index] = vertices[start.Index] with { Point = one.WallRail.ControlPoints[0] };
        vertices[joint.Index] = vertices[joint.Index] with { Point = one.Joint.ControlPoints[0] };
        vertices[end.Index] = vertices[end.Index] with { Point = two.WallRail.ControlPoints[^1] };
        var lowStart = AppendVertex(one.FloorRail.ControlPoints[0]);
        var lowJoint = AppendVertex(one.Joint.ControlPoints[^1]);
        var lowEnd = AppendVertex(two.FloorRail.ControlPoints[^1]);
        var firstFloor = AppendEdge(one.FloorRail, lowStart, lowJoint);
        var lastFloor = AppendEdge(two.FloorRail, lowJoint, lowEnd);
        var firstEnd = AppendEdge(one.Cut.Curve, start, lowStart, one.Standoff?.Generator.Allowance);
        var lastEnd = AppendEdge(two.Cut.Curve, end, lowEnd, two.Standoff?.Generator.Allowance);
        var shared = AppendEdge(one.Joint, joint, lowJoint);
        edges[one.Guide.Index] = new(one.WallRail, firstDomain.U, start, joint) { Tolerance = body.GetEdge(one.Guide).Tolerance };
        edges[two.Guide.Index] = new(two.WallRail, lastDomain.U, joint, end) { Tolerance = body.GetEdge(two.Guide).Tolerance };

        var edits = new Dictionary<BrepEdgeId, (BrepVertexId From, BrepVertexId To)>();
        if (!edits.TryAdd(one.End.First, (start, start)) || !edits.TryAdd(one.End.Second, (start, lowStart)) ||
            !edits.TryAdd(two.End.First, (end, end)) || !edits.TryAdd(two.End.Second, (end, lowEnd)) || !edits.TryAdd(oldSeam, (joint, joint)))
            return false;
        var standoffTrims = new Dictionary<BrepEdgeId, BSplineCurve>();
        foreach (var (id, (from, to)) in edits)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[id.Index];
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || (a == from) == (b == from))
                return false;
            var standoff = id == one.End.First ? one.Standoff : id == two.End.First ? two.Standoff : null;
            if (standoff is not null)
            {
                if (from != to || !TryExtendBossRootStandoffClock(id, edge, from, vertices, standoff.Generator,
                        tolerance, out var extended, out var capTrim))
                    return false;
                edges[id.Index] = extended;
                standoffTrims.Add(id, capTrim);
            }
            else
            {
                if (!TryRetainBossRootLineClock(edge, a == from ? to : a, b == from ? to : b, vertices, tolerance,
                        cancellationToken, out var moved))
                    return false;
                edges[id.Index] = moved;
            }
        }
        if (!ExtendCap(one) || !ExtendCap(two) || !ExtendFloor() ||
            !CoverNominalGeneratorLift(one) || !CoverNominalGeneratorLift(two))
            return false;

        var slots = new Dictionary<BrepLoopId, int[]>();
        if (!Rewrite(wall, null, default, default, default) || !Rewrite(floor, null, default, default, default) ||
            !Rewrite(one.End.Id, one, start, lowStart, firstEnd) || !Rewrite(two.End.Id, two, end, lowEnd, lastEnd))
            return false;
        var topFirstUv = BossRootLineUv(new(firstDomain.U.Min, v.Min, 0), new(firstDomain.U.Max, v.Min, 0), firstDomain.U);
        var topLastUv = BossRootLineUv(new(lastDomain.U.Min, v.Min, 0), new(lastDomain.U.Max, v.Min, 0), lastDomain.U);
        var firstFloorUv = BossRootLineUv(new(one.FloorU, v.Max, 0), new(one.JointU, v.Max, 0), edges[firstFloor.Index].Interval);
        var lastFloorUv = BossRootLineUv(new(two.JointU, v.Max, 0), new(two.FloorU, v.Max, 0), edges[lastFloor.Index].Interval);
        var firstJointUv = BossRootLineUv(new(one.JointU, v.Min, 0), new(one.JointU, v.Max, 0), v);
        var lastJointUv = BossRootLineUv(new(two.JointU, v.Min, 0), new(two.JointU, v.Max, 0), v);
        BrepLoopId firstLoop = new(loops.Count);
        loops.Add(new BrepLoop(new BrepEdgeUse[]
        {
            new(one.Guide, false, topFirstUv), new(shared, false, firstJointUv),
            new(firstFloor, true, firstFloorUv), new(firstEnd, true, one.Cut.TorusParameters),
        }));
        BrepLoopId lastLoop = new(loops.Count);
        loops.Add(new BrepLoop(new BrepEdgeUse[]
        {
            new(two.Guide, false, topLastUv), new(lastEnd, false, two.Cut.TorusParameters),
            new(lastFloor, true, lastFloorUv), new(shared, true, lastJointUv),
        }));

        BrepFaceId firstFace = new(faces.Count);
        BrepFaceId lastFace = new(faces.Count + 1);
        var authored = body.Shells.ToArray();
        var shells = new BrepShell[authored.Length];
        bool? primary = null;
        for (var i = 0; i < authored.Length; i++)
        {
            var shell = authored[i];
            if (shell.Vertex is not null || !shell.WireEdges.IsEmpty || shell.Faces.Length != body.Faces.Length)
                return false;
            var reverse = !Direction(shell, wall, one.Guide);
            if (Direction(shell, wall, two.Guide) == reverse || Direction(shell, floor, firstFloor) != reverse ||
                Direction(shell, floor, lastFloor) != reverse || Direction(shell, one.End.Id, firstEnd) != reverse ||
                Direction(shell, two.End.Id, lastEnd) == reverse)
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                primary = reverse;
            shells[i] = new(shell.Region, [.. shell.Faces, new(firstFace, reverse), new(lastFace, reverse)]);
        }
        if (primary is not { } side)
            return false;
        faces.Add(new(one.Chart.Spline, [firstLoop], side, modeledDomain: firstDomain, surfaceLabel: one.Label));
        faces.Add(new(two.Chart.Spline, [lastLoop], side, modeledDomain: lastDomain, surfaceLabel: two.Label));

        var radials = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            if (i == one.Guide.Index || i == two.Guide.Index || body.GetAuthoredRadialUses(i) is not { } cycle)
                continue;
            radials[i] = Array.ConvertAll(cycle, use =>
            {
                var loop = body.GetFace(use.Face).Loops[use.LoopIndex];
                return slots.TryGetValue(loop, out var moved) ? use with { TrimIndex = moved[use.TrimIndex] } : use;
            });
        }
        var candidate = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
            body.Regions.ToArray(), radials, tolerance: body.Tolerance);
        foreach (var id in edits.Keys.Concat([firstFloor, lastFloor, shared]))
            if (!standoffTrims.ContainsKey(id) && !candidate.TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken))
                return false;
        if (!HasStandoffGeneratorLifts(one) || !HasStandoffGeneratorLifts(two) ||
            !HasWallRailLifts(one, firstFace) || !HasWallRailLifts(two, lastFace) ||
            !HasTerminalLifts(one, firstEnd, firstFace) || !HasTerminalLifts(two, lastEnd, lastFace))
            return false;
        if (!CoverStandoffCapVertex(one, start) || !CoverStandoffCapVertex(two, end))
            return false;
        if (vertices[start.Index].Tolerance != candidate.GetVertex(start).Tolerance ||
            vertices[end.Index].Tolerance != candidate.GetVertex(end).Tolerance)
            candidate = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
                body.Regions.ToArray(), radials, tolerance: body.Tolerance);
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        rounded = candidate;
        return true;

        bool CoverStandoffCapVertex(BossRootPiece piece, BrepVertexId vertexId)
        {
            if (piece.Standoff is not { } standoff)
                return true;
            var cap = candidate.GetFace(piece.End.Id);
            var vertex = vertices[vertexId.Index];
            var domain = cap.Surface.ActiveSurfaceBounds;
            if (standoff.Generator.NearVertex != vertexId || !ReferenceEquals(cap.Plane, standoff.Plane) ||
                !standoff.Plane.TryDropPoint(vertex.Point, out var foot, domain) || !domain.Contains(foot.Parameters))
                return false;
            var currentZone = vertex.Tolerance > 0 ? vertex.Tolerance : body.Tolerance;
            if (foot.Distance <= currentZone / 2)
                return true;

            // Full uses the same bounded cap drop for both trims incident at this moved vertex.
            // Enclose its represented support witness before spending the existing generator allowance.
            var plane = standoff.Plane;
            var lifted = new RoundedVector3d(plane.Origin) +
                new RoundedVector3d(plane.AxisU) * foot.Parameters.X +
                new RoundedVector3d(plane.AxisV) * foot.Parameters.Y;
            var planeGap = (new RoundedVector3d(vertex.Point) - lifted).ScaledLength().High;
            var required = ((RoundedInterval)Math.Max(foot.Distance, planeGap))
                .TightAdd(Brep.BoundEdgeTrimPlaneForm(plane, cap.NurbsForm)).High;
            if (!(required <= standoff.Generator.Allowance))
                return false;
            var grown = 2 * required;
            if (!double.IsFinite(grown))
                return false;
            vertices[vertexId.Index] = vertex with { Tolerance = grown };
            return true;
        }

        bool HasWallRailLifts(BossRootPiece piece, BrepFaceId roundFace)
        {
            var edge = candidate.GetEdge(piece.Guide);
            if (candidate.GetRadialEdgeUses(piece.Guide).Length != 2)
                return false;
            var round = candidate.GetFace(roundFace);
            var cylinder = candidate.GetFace(wall);
            var roundTrim = ReadPairedTrim(piece.Guide, roundFace);
            var wallTrim = ReadPairedTrim(piece.Guide, wall);
            if (roundTrim is null || !ReferenceEquals(wallTrim, piece.WallTrim) ||
                !ReferenceEquals(edge.Curve, piece.WallRail) ||
                !ReferenceEquals(cylinder.NurbsForm, body.GetFace(wall).NurbsForm))
                return false;

            // The retained cylinder occurrence keeps the authored edge zone. The new round
            // occurrence still needs a whole lift within the construction tolerance.
            var wallReach = Math.Max(tolerance, edge.Tolerance / 2);
            return double.IsFinite(wallReach) &&
                CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, piece.WallTrim, cylinder.NurbsForm,
                    cylinder.ModeledDomain ?? cylinder.NurbsForm.ActiveSurfaceBounds, edge.Interval, wallReach, cancellationToken, out _) &&
                CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, roundTrim, round.NurbsForm, piece.Chart.ModeledDomain,
                    edge.Interval, tolerance, cancellationToken, out _);
        }

        bool CoverNominalGeneratorLift(BossRootPiece piece)
        {
            if (piece.Standoff is not { Generator: { UsesNominalRoundoff: true } proof } standoff)
                return true;
            var cap = faces[standoff.Face.Id.Index];
            if (!ReferenceEquals(cap.Plane, standoff.Plane) || cap.ModeledDomain is not { } domain ||
                edges[proof.Edge.Index].Curve is not BSplineCurve { Degree: 1, Weights.IsEmpty: true } line ||
                !standoffTrims.TryGetValue(proof.Edge, out var trim) ||
                !TryBoundStandoffCapLine(line, trim, standoff.Plane, cap.NurbsForm, domain, out var measured) ||
                !(measured <= proof.Allowance))
                return false;

            // Retain the original edge zone when it covers the continued lift. The nominal
            // contact only authorizes the newly measured construction debit of this edge.
            var edge = edges[proof.Edge.Index];
            if (measured > edge.Tolerance)
                edges[proof.Edge.Index] = edge with { Tolerance = measured };
            return true;
        }

        bool HasStandoffGeneratorLifts(BossRootPiece piece)
        {
            if (piece.Standoff is not { } standoff)
                return true;
            var id = piece.End.First;
            var edge = candidate.GetEdge(id);
            var cap = candidate.GetFace(piece.End.Id);
            var host = candidate.GetFace(wall);
            if (standoff.Face.Id != piece.End.Id || standoff.Generator.Edge != id ||
                !ReferenceEquals(standoff.Plane, cap.Plane) || cap.ModeledDomain is not { } capDomain ||
                !ReferenceEquals(host.NurbsForm, body.GetFace(wall).NurbsForm) ||
                candidate.GetRadialEdgeUses(id) is not [var a, var b] || a.IsUpper == b.IsUpper ||
                !((a.Face == piece.End.Id && b.Face == wall) || (a.Face == wall && b.Face == piece.End.Id)) ||
                !standoffTrims.TryGetValue(id, out var capTrim) ||
                !ReferenceEquals(ReadPairedTrim(id, piece.End.Id), capTrim) ||
                ReadPairedTrim(id, wall) is not { } wallTrim ||
                edge.Curve is not BSplineCurve { Degree: 1, Weights.IsEmpty: true } line ||
                !edge.Interval.HasSameBounds(capTrim.DomainStart, capTrim.DomainEnd) ||
                !edge.Interval.HasSameBounds(wallTrim.DomainStart, wallTrim.DomainEnd) ||
                capTrim.ControlPoints.Length != 2 || line.ControlPoints.Length != 2 ||
                !line.Knots.SequenceEqual(capTrim.Knots))
                return false;

            // The affine carrier and the continued authored pcurve share two
            // controls and an intrinsic clock. Their largest endpoint residual
            // bounds the entire cap lift. The cylinder gets the tight proof.
            if (!TryBoundStandoffCapLine(line, capTrim, standoff.Plane, cap.NurbsForm, capDomain, out var lift) ||
                !(lift <= Math.Min(edge.Tolerance, standoff.Generator.Allowance)))
                return false;
            return CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, wallTrim, host.NurbsForm,
                host.ModeledDomain ?? host.NurbsForm.ActiveSurfaceBounds, edge.Interval, tolerance, cancellationToken, out _);
        }

        bool HasTerminalLifts(BossRootPiece piece, BrepEdgeId id, BrepFaceId roundFace)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cut = piece.Cut;
            var cap = candidate.GetFace(piece.End.Id);
            var torus = candidate.GetFace(roundFace);
            var edge = candidate.GetEdge(id);
            if (candidate.GetRadialEdgeUses(id).Length != 2 ||
                !ReferenceEquals(edge.Curve, cut.Curve) ||
                !ReferenceEquals(ReadPairedTrim(id, piece.End.Id), cut.PlaneParameters) ||
                !ReferenceEquals(ReadPairedTrim(id, roundFace), cut.TorusParameters) ||
                !ReferenceEquals(torus.NurbsForm, piece.Chart.Spline) || torus.ModeledDomain != piece.Chart.ModeledDomain ||
                cap.Plane is not { } plane || !ReferenceEquals(plane, body.GetFace(piece.End.Id).Plane) ||
                cap.ModeledDomain is not { } domain)
                return false;
            foreach (var point in cut.PlaneParameters.ControlPoints)
                if (!domain.Contains(new Point2d(point.X, point.Y)))
                    return false;

            // The fitter enclosed both installed UV lifts over the same spatial clock.
            // The affine plane certificate also pays for its represented bilinear patch.
            var planeFormDebit = Brep.BoundEdgeTrimPlaneForm(plane, cap.NurbsForm);
            var capReach = tolerance;
            if (piece.Standoff is { } standoff)
            {
                if (standoff.Face.Id != piece.End.Id || !ReferenceEquals(standoff.Plane, plane) ||
                    !edge.Interval.HasSameBounds(cut.PlaneParameters.DomainStart, cut.PlaneParameters.DomainEnd) ||
                    !edge.Interval.HasSameBounds(cut.TorusParameters.DomainStart, cut.TorusParameters.DomainEnd))
                    return false;
                capReach = Math.Min(edge.Tolerance, standoff.Generator.Allowance);
            }
            return cut.TorusLiftDeviationBound >= 0 && cut.TorusLiftDeviationBound <= tolerance &&
                cut.PlaneLiftDeviationBound >= 0 &&
                ((RoundedInterval)cut.PlaneLiftDeviationBound).TightAdd(planeFormDebit).High <= capReach;
        }

        ICurve3d? ReadPairedTrim(BrepEdgeId id, BrepFaceId face)
        {
            var range = candidate.GetEdge(id).Interval;
            foreach (var use in candidate.GetRadialEdgeUses(id))
                if (use.Face == face &&
                    candidate.GetLoop(candidate.GetFace(face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve is { } trim &&
                    trim.DomainStart <= range.Min && range.Max <= trim.DomainEnd)
                    return trim;
            return null;
        }

        BrepVertexId AppendVertex(Point3d point)
        {
            BrepVertexId id = new(vertices.Count);
            vertices.Add(new(point) { Tolerance = tolerance });
            return id;
        }

        BrepEdgeId AppendEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b, double? capZone = null)
        {
            BrepEdgeId id = new(edges.Count);
            edges.Add(new(curve, new(curve.DomainStart, curve.DomainEnd), a, b) { Tolerance = capZone ?? tolerance });
            return id;
        }

        bool ExtendCap(BossRootPiece piece)
        {
            var cap = faces[piece.End.Id.Index];
            if (cap.Plane is not { } plane || cap.ModeledDomain is not { } domain)
                return false;
            foreach (var point in piece.Cut.PlaneParameters.ControlPoints)
                domain = domain.Include(new Point2d(point.X, point.Y));
            if (piece.Standoff is { } standoff &&
                (!ReferenceEquals(standoff.Plane, plane) || !standoffTrims.ContainsKey(piece.End.First)))
                return false;
            // The held lines are rebuilt on their intrinsic clocks. Their endpoint
            // projections can extend just beyond the rib's UV control hull.
            foreach (var edgeId in new[] { piece.End.First, piece.End.Second })
            {
                var trim = standoffTrims.TryGetValue(edgeId, out var retained) ? retained : ProjectPlane(cap, edges[edgeId.Index]);
                foreach (var point in trim.ControlPoints)
                    domain = domain.Include(new Point2d(point.X, point.Y));
            }
            faces[piece.End.Id.Index] = new BrepFace(plane, domain, cap.Loops.ToArray(), cap.FirstSideIsReversed, cap.MassAttribute)
                .WithTolerance(cap.Tolerance);
            return true;
        }

        bool ExtendFloor()
        {
            var support = faces[floor.Index];
            if (support.Plane is not { } plane || support.ModeledDomain is not { } originalDomain)
                return false;
            var domain = originalDomain;
            foreach (var rail in new[] { firstFloor, lastFloor })
                foreach (var point in ProjectPlane(support, edges[rail.Index]).ControlPoints)
                    domain = domain.Include(new Point2d(point.X, point.Y));
            if (domain != originalDomain)
                faces[floor.Index] = new BrepFace(plane, domain, support.Loops.ToArray(), support.FirstSideIsReversed,
                    support.MassAttribute).WithTolerance(support.Tolerance);
            return true;
        }

        bool Rewrite(BrepFaceId id, BossRootPiece? terminal, BrepVertexId root, BrepVertexId low, BrepEdgeId cut)
        {
            var face = faces[id.Index];
            var loopId = face.Loops[0];
            var before = body.GetLoop(loopId);
            var after = new List<BrepTrim>(before.TrimCount + 1);
            var map = new int[before.TrimCount];
            var inserted = false;
            for (var i = 0; i < before.TrimCount; i++)
            {
                var trim = before.GetTrim(i);
                if (trim.Edge is not { } edgeId)
                    return false;
                map[i] = after.Count;
                var piece = edgeId == one.Guide ? one : edgeId == two.Guide ? two : null;
                if (piece is not null)
                {
                    var newId = id == floor ? (edgeId == one.Guide ? firstFloor : lastFloor) : edgeId;
                    var uv = id == wall ? piece.WallTrim : ProjectPlane(face, edges[newId.Index]);
                    after.Add(trim with { Edge = newId, ParameterCurve = uv });
                }
                else if (edits.ContainsKey(edgeId))
                {
                    var edge = edges[edgeId.Index];
                    ICurve3d? uv;
                    if (terminal?.Standoff is { } cap && edgeId == terminal.End.First)
                    {
                        if (!ReferenceEquals(trim.ParameterCurve, cap.Generator.CapTrim) ||
                            !standoffTrims.TryGetValue(edgeId, out var capTrim))
                            return false;
                        uv = capTrim;
                    }
                    else if (id == wall)
                    {
                        var tangentU = one.CompletedTangentLead && edgeId == one.End.First
                            ? one.WallTrim.Evaluate(one.WallTrim.DomainStart).X : (double?)null;
                        uv = ProjectRuling(face, body.GetEdge(edgeId), edge, trim.ParameterCurve, start, tangentU);
                    }
                    else
                        uv = ProjectPlane(face, edge);
                    if (uv is null)
                        return false;
                    after.Add(trim with { ParameterCurve = uv });
                    if (terminal is not null && (edgeId == terminal.End.First || edgeId == terminal.End.Second))
                    {
                        var old = body.GetEdge(edgeId);
                        if ((trim.IsReversed ? old.StartVertex : old.EndVertex) != root)
                            continue;
                        if (inserted)
                            return false;
                        var target = trim.IsReversed ? edge.StartVertex : edge.EndVertex;
                        if (target != low && target != root)
                            return false;
                        after.Add(new(cut, null, target == low, terminal.Cut.PlaneParameters));
                        inserted = true;
                    }
                }
                else
                {
                    after.Add(trim);
                }
            }
            if (terminal is not null && !inserted)
                return false;
            loops[loopId.Index] = new(after.ToArray());
            slots.Add(loopId, map);
            return true;
        }

        bool Direction(BrepShell shell, BrepFaceId face, BrepEdgeId edge)
        {
            var side = shell.Faces.ToArray().Single(use => use.Face == face);
            var trim = loops[faces[face.Index].Loops[0].Index].Edges.ToArray().Single(use => use.Edge == edge);
            return side.IsReversed ^ trim.IsReversed;
        }
    }

    private static bool TryBoundStandoffCapLine(BSplineCurve line, BSplineCurve trim, PlanarSurface3d plane,
        BSplineSurface capForm, Bounds2d capDomain, out double lift)
    {
        lift = 0;
        if (trim.ControlPoints.Length != 2 || line.ControlPoints.Length != 2 || !line.Knots.SequenceEqual(trim.Knots))
            return false;
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        var formDebit = Brep.BoundEdgeTrimPlaneForm(plane, capForm);
        for (var i = 0; i < 2; i++)
        {
            var uv = trim.ControlPoints[i];
            if (!capDomain.Contains(new(uv.X, uv.Y)))
                return false;
            var residual = new RoundedVector3d(line.ControlPoints[i]) - (origin + u * uv.X + v * uv.Y);
            lift = Math.Max(lift, residual.ScaledLength().TightAdd(formDebit).High);
        }
        return double.IsFinite(lift);
    }

    private static bool TryExtendBossRootStandoffClock(BrepEdgeId id, BrepEdge source, BrepVertexId moving,
        IReadOnlyList<BrepVertex> vertices, BossRootStandoffGenerator proof, double tolerance, out BrepEdge edge,
        [NotNullWhen(true)] out BSplineCurve? capTrim)
    {
        edge = default;
        capTrim = null;
        var nearFirst = proof.NearParameter == proof.Clock.Min;
        var firstId = nearFirst ? proof.NearVertex : proof.FarVertex;
        var lastId = nearFirst ? proof.FarVertex : proof.NearVertex;
        if (moving != proof.NearVertex || source.StartVertex != firstId || source.EndVertex != lastId ||
            !ReferenceEquals(source.Curve, proof.Carrier) || source.Interval != proof.Clock ||
            proof.Clock != new ParameterInterval(0, 1) || proof.NearParameter is not (0 or 1) ||
            !TryReadStandoffUnitUv(proof.CapTrim, out var uvStart, out var uvEnd))
            return false;
        var moved = vertices[moving.Index].Point;
        if (!proof.FitsExtension(id, moved, tolerance))
            return false;
        var first = nearFirst ? proof.NearPoint : proof.FarPoint;
        var last = nearFirst ? proof.FarPoint : proof.NearPoint;
        var native = source.NativeLineBasis ?? (source.Curve is LineSegment3d line ? line : (LineSegment3d?)null);
        if (source.IsNativeBareLine == true && native is null ||
            native is { } authored && (authored.Start != first || authored.End != last))
            return false;
        var direction = last.OffsetFrom(first);
        var lengthSquared = direction.LengthSquared;
        if (!(lengthSquared > 0 && double.IsFinite(lengthSquared)))
            return false;
        var parameter = moved.OffsetFrom(first).Dot(direction) / lengthSquared;
        if (!double.IsFinite(parameter) || (nearFirst ? parameter >= proof.Clock.Min : parameter <= proof.Clock.Max))
            return false;
        var point = new Point3d(Math.FusedMultiplyAdd(parameter, direction.X, first.X),
            Math.FusedMultiplyAdd(parameter, direction.Y, first.Y), Math.FusedMultiplyAdd(parameter, direction.Z, first.Z));
        if (!CurveGapQueries.TryBoundPointDistance(point, moved, out var nearGap) || !(nearGap <= tolerance / 2) ||
            !CurveGapQueries.TryBoundPointDistance(proof.FarPoint, vertices[proof.FarVertex.Index].Point, out var farGap) ||
            !(farGap <= proof.Allowance / 2))
            return false;

        // The far control, vertex and original end of the native clock are held.
        // Extend the original cap pcurve as well, so its held UV endpoint stays exact.
        var clock = nearFirst ? new ParameterInterval(parameter, proof.Clock.Max) : new(proof.Clock.Min, parameter);
        double[] knots = [clock.Min, clock.Min, clock.Max, clock.Max];
        BSplineCurve carrier = new(1, [nearFirst ? point : first, nearFirst ? last : point], knots);
        edge = (source with { Curve = carrier, Interval = clock }).WithNativeCarrier(
            native.HasValue ? true : source.IsNativeBareLine, native);
        var farUv = nearFirst ? uvEnd : uvStart;
        var newUv = new Point3d(Math.FusedMultiplyAdd(parameter, uvEnd.X - uvStart.X, uvStart.X),
            Math.FusedMultiplyAdd(parameter, uvEnd.Y - uvStart.Y, uvStart.Y), 0);
        var heldUv = new Point3d(farUv.X, farUv.Y, 0);
        capTrim = new(1, [nearFirst ? newUv : heldUv, nearFirst ? heldUv : newUv], knots);
        return true;
    }

    private static bool TryRetainBossRootLineClock(BrepEdge source, BrepVertexId start, BrepVertexId end,
        IReadOnlyList<BrepVertex> vertices, double tolerance, CancellationToken cancellationToken, out BrepEdge edge)
    {
        edge = default;
        if (source.CurveLabel is not null)
            return false;
        var nativeBasis = source.NativeLineBasis ?? (source.Curve is LineSegment3d line ? line : (LineSegment3d?)null);
        LineSegment3d affine;
        if (nativeBasis is { } saved)
            affine = saved;
        else
        {
            // A Boolean generator can arrive as a higher-degree rational spline. Keep its
            // clock only when the whole source curve agrees with the affine candidate.
            if (source.Curve is not BSplineCurve spline || source.Interval != new ParameterInterval(0, 1))
                return false;
            affine = new(spline.Evaluate(0), spline.Evaluate(1));
            if (!CurveGapQueries.TryProveSplineCorrespondence(spline, affine.ToBSplineCurve(), source.Interval,
                    tolerance / 4, cancellationToken, out _))
                return false;
        }
        var direction = affine.End.OffsetFrom(affine.Start);
        if (!direction.TryGetLengthAndDirection(out var length, out var unit))
            return false;
        var a = vertices[start.Index].Point;
        var b = vertices[end.Index].Point;
        var first = a.OffsetFrom(affine.Start).Dot(unit) / length;
        var last = b.OffsetFrom(affine.Start).Dot(unit) / length;
        if (start == source.StartVertex && a.OffsetFrom(source.Curve.Evaluate(source.Interval.Min)).Length <= tolerance / 8)
            first = source.Interval.Min;
        if (end == source.EndVertex && b.OffsetFrom(source.Curve.Evaluate(source.Interval.Max)).Length <= tolerance / 8)
            last = source.Interval.Max;
        if (!(first < last && double.IsFinite(first) && double.IsFinite(last)))
            return false;
        var p = At(first);
        var q = At(last);
        if (!(p.OffsetFrom(a).Length <= tolerance / 2 && q.OffsetFrom(b).Length <= tolerance / 2))
            return false;
        ParameterInterval clock = new(first, last);
        if (source.Curve is LineSegment3d && source.Interval != new ParameterInterval(0, 1) &&
            first >= 0 && last <= 1)
        {
            edge = source with { Interval = clock, StartVertex = start, EndVertex = end };
            return true;
        }
        BSplineCurve form = new(1, [p, q], [first, first, last, last]);
        edge = (source with { Curve = form, Interval = clock, StartVertex = start, EndVertex = end })
            .WithNativeCarrier(nativeBasis.HasValue ? true : source.IsNativeBareLine, nativeBasis);
        return true;

        Point3d At(double t) => new(Math.FusedMultiplyAdd(t, direction.X, affine.Start.X),
            Math.FusedMultiplyAdd(t, direction.Y, affine.Start.Y), Math.FusedMultiplyAdd(t, direction.Z, affine.Start.Z));
    }

    private static BSplineCurve ProjectPlane(BrepFace face, BrepEdge edge)
    {
        var plane = face.Plane ?? throw new ArithmeticException("The retained boss-root trim requires an affine support.");
        var spline = (edge.Curve is LineSegment3d line ? line.ToBSplineCurve(edge.Interval) :
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval)) ??
            throw new ArithmeticException("The retained boss-root trim needs a spline on the edge clock.");
        var points = Array.ConvertAll(spline.ControlPoints.ToArray(), point =>
        {
            var uv = plane.GetParameters(point);
            return new Point3d(uv.X, uv.Y, 0);
        });
        return new BSplineCurve(spline.Degree, points, spline.Knots, spline.Weights);
    }

    private static ICurve3d? ProjectRuling(BrepFace face, BrepEdge source, BrepEdge edge, ICurve3d original,
        BrepVertexId tangentVertex, double? completedTangentU)
    {
        var surface = face.Surface;
        if (original is BoundedUvCurve && BrepCurveGeometry.ReadExactAffineSpline(original, source.Interval) is { } bounded)
            original = bounded;
        Point3d a, b;
        if (completedTangentU is { } u)
        {
            // The repaired wall rail identifies the held generator's angle. Its other
            // endpoint already has that angle in the original wall occurrence.
            a = original.Evaluate(source.Interval.Min);
            b = original.Evaluate(source.Interval.Max);
            var angular = surface.ActiveSurfaceBounds.U;
            var farU = source.StartVertex == tangentVertex ? b.X : a.X;
            if (!angular.Contains(u) || Math.Abs(farU - u) > OpenChartRoundoff(angular) || a.Y == b.Y)
                return null;
            a = new(u, a.Y, 0);
            b = new(u, b.Y, 0);
        }
        else if (!TryReadOpenIsoTrim(surface, original, out a, out b) || a.X != b.X)
            return null;
        var origin = source.Curve.Evaluate(source.Interval.Min);
        var last = source.Curve.Evaluate(source.Interval.Max);
        if (!last.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var along))
            return null;
        var firstAxial = Read(edge.Curve.Evaluate(edge.Interval.Min));
        var lastAxial = Read(edge.Curve.Evaluate(edge.Interval.Max));
        var domain = surface.ActiveSurfaceBounds.V;
        return domain.Contains(firstAxial, OpenChartRoundoff(domain)) && domain.Contains(lastAxial, OpenChartRoundoff(domain))
            ? BossRootLineUv(new(a.X, domain.Clamp(firstAxial), 0), new(b.X, domain.Clamp(lastAxial), 0), edge.Interval) : null;

        double Read(Point3d point) => a.Y + (b.Y - a.Y) * (point.OffsetFrom(origin).Dot(along) / length);
    }

    private static ICurve3d BossRootLineUv(Point3d a, Point3d b, ParameterInterval range) =>
        new LineSegment3d(a, b).ToBSplineCurve().Reparameterize(range);
}
