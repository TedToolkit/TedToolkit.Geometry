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
        var firstEnd = AppendEdge(one.Cut.Curve, start, lowStart);
        var lastEnd = AppendEdge(two.Cut.Curve, end, lowEnd);
        var shared = AppendEdge(one.Joint, joint, lowJoint);
        edges[one.Guide.Index] = new(one.WallRail, firstDomain.U, start, joint) { Tolerance = body.GetEdge(one.Guide).Tolerance };
        edges[two.Guide.Index] = new(two.WallRail, lastDomain.U, joint, end) { Tolerance = body.GetEdge(two.Guide).Tolerance };

        var edits = new Dictionary<BrepEdgeId, (BrepVertexId From, BrepVertexId To)>();
        if (!edits.TryAdd(one.End.First, (start, start)) || !edits.TryAdd(one.End.Second, (start, lowStart)) ||
            !edits.TryAdd(two.End.First, (end, end)) || !edits.TryAdd(two.End.Second, (end, lowEnd)) || !edits.TryAdd(oldSeam, (joint, joint)))
            return false;
        foreach (var (id, (from, to)) in edits)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[id.Index];
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || (a == from) == (b == from) ||
                !TryRetainBossRootLineClock(edge, a == from ? to : a, b == from ? to : b, vertices, tolerance, out var moved))
                return false;
            edges[id.Index] = moved;
        }
        if (!ExtendCap(one) || !ExtendCap(two))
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
            if (!candidate.TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken))
                return false;
        if (!HasWallRailLifts(one, firstFace) || !HasWallRailLifts(two, lastFace) ||
            !HasTerminalLifts(one, firstEnd, firstFace) || !HasTerminalLifts(two, lastEnd, lastFace))
            return false;
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        rounded = candidate;
        return true;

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
            return cut.TorusLiftDeviationBound >= 0 && cut.TorusLiftDeviationBound <= tolerance &&
                cut.PlaneLiftDeviationBound >= 0 &&
                ((RoundedInterval)cut.PlaneLiftDeviationBound).TightAdd(planeFormDebit).High <= tolerance;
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

        BrepEdgeId AppendEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b)
        {
            BrepEdgeId id = new(edges.Count);
            edges.Add(new(curve, new(curve.DomainStart, curve.DomainEnd), a, b) { Tolerance = tolerance });
            return id;
        }

        bool ExtendCap(BossRootPiece piece)
        {
            var cap = faces[piece.End.Id.Index];
            if (cap.Plane is not { } plane || cap.ModeledDomain is not { } domain)
                return false;
            foreach (var point in piece.Cut.PlaneParameters.ControlPoints)
                domain = domain.Include(new Point2d(point.X, point.Y));
            faces[piece.End.Id.Index] = new BrepFace(plane, domain, cap.Loops.ToArray(), cap.FirstSideIsReversed, cap.MassAttribute)
                .WithTolerance(cap.Tolerance);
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
                    var uv = id == wall ? ProjectRuling(face, body.GetEdge(edgeId), edge, trim.ParameterCurve) : ProjectPlane(face, edge);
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

    private static bool TryRetainBossRootLineClock(BrepEdge source, BrepVertexId start, BrepVertexId end,
        IReadOnlyList<BrepVertex> vertices, double tolerance, out BrepEdge edge)
    {
        edge = default;
        LineSegment3d? basis = source.NativeLineBasis ??
            (source.Curve is LineSegment3d line && source.Interval == new ParameterInterval(0, 1) ? line : null);
        if (basis is not { } affine || source.CurveLabel is not null)
            return false;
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
        BSplineCurve form = new(1, [p, q], [first, first, last, last]);
        edge = (source with { Curve = form, Interval = clock, StartVertex = start, EndVertex = end }).WithNativeCarrier(true, affine);
        return true;

        Point3d At(double t) => new(Math.FusedMultiplyAdd(t, direction.X, affine.Start.X),
            Math.FusedMultiplyAdd(t, direction.Y, affine.Start.Y), Math.FusedMultiplyAdd(t, direction.Z, affine.Start.Z));
    }

    private static ICurve3d ProjectPlane(BrepFace face, BrepEdge edge)
    {
        var plane = face.Plane ?? throw new ArithmeticException("The retained boss-root trim requires an affine support.");
        var spline = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) ??
            throw new ArithmeticException("The retained boss-root trim needs a spline on the edge clock.");
        var points = Array.ConvertAll(spline.ControlPoints.ToArray(), point =>
        {
            var uv = plane.GetParameters(point);
            return new Point3d(uv.X, uv.Y, 0);
        });
        return new BSplineCurve(spline.Degree, points, spline.Knots, spline.Weights);
    }

    private static ICurve3d? ProjectRuling(BrepFace face, BrepEdge source, BrepEdge edge, ICurve3d original)
    {
        var surface = face.Surface;
        if (!TryReadOpenIsoTrim(surface, original, out var a, out var b) || a.X != b.X)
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
