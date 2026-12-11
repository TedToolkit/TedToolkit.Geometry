// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the terminal-plane rail in fillet_solver/p5/end_sections_fit.rs and the holed-pocket case in round_end_past_side_edge.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record PocketHoleStock(PlanarTaperFace Front, PlanarTaperFace Roof, PlanarTaperFace Shelf,
        PlanarTaperCap Far, PlanarTaperCap Near, BrepFaceId Bore, BrepEdgeId Lip, BrepEdgeId Tangent,
        BrepVertexId FarCorner, BrepVertexId NearCorner, BrepVertexId StepCorner, Vector3d Axis,
        double StepDepth, double TotalDepth, double PocketWidth, double Roundoff);

    internal sealed record PocketHoleRoundEnd(BSplineCurve FarRib, BSplineCurve NearRib, BSplineSurface Band,
        CylinderFaceLabel Label, BrepFaceId FarOwner, BrepFaceId NearOwner, BrepFaceId BoreOwner,
        BrepEdgeId Tangent, BrepEdgeId Lip, double? ShelfStation, BSplineCurve FarParameters,
        BSplineCurve NearParameters, Bounds2d FarDomain, Bounds2d NearDomain);

    internal static bool TryPreparePocketHoleRoundEnd(Brep body, BrepEdgeId guide, double radius, double tolerance,
        [NotNullWhen(true)] out PocketHoleRoundEnd? geometry, CancellationToken cancellationToken = default)
    {
        geometry = null;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            return TryReadPocketHoleStock(body, guide, radius, tolerance, cancellationToken, out var stock) &&
                TryBuildPocketHoleRibs(body, radius, tolerance, stock, cancellationToken, out geometry);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    internal static bool TryRoundPlanarPocketHoleEndOverflow(Brep body, BrepEdgeId guide, double radius, double tolerance,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId cylinder, CancellationToken cancellationToken = default)
    {
        result = null;
        cylinder = default;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (!TryReadPocketHoleStock(body, guide, radius, tolerance, cancellationToken, out var stock) ||
                !TryBuildPocketHoleRibs(body, radius, tolerance, stock, cancellationToken, out var ribs) ||
                !TryClosePocketHoleRound(body, guide, stock, ribs, tolerance, cancellationToken, out result))
                return false;
            cylinder = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadPocketHoleStock(Brep body, BrepEdgeId guide, double radius, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out PocketHoleStock? stock)
    {
        stock = null;
        if (!(tolerance > 0 && double.IsFinite(tolerance) && radius > tolerance && double.IsFinite(radius)) ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (11, 26, 17, 11) ||
            body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid ||
            (uint)guide.Index >= body.Edges.Length || body.GetRadialEdgeUses(guide) is not [var a, var b] ||
            body.GetEdge(guide) is not { StartVertex: { } first, EndVertex: { } last } ||
            body.Shells.ToArray().Where(shell => !body.GetRegion(shell.Region).IsVoid).ToArray() is not [var shell])
            return false;
        var planes = new List<PlanarTaperFace>();
        BrepFaceId? bore = null;
        CylinderFaceLabel? hole = null;
        foreach (var side in shell.Faces)
        {
            token.ThrowIfCancellationRequested();
            var face = body.GetFace(side.Face);
            if (face is not { Loops.Length: 1, ProceduralBlend: null, ProceduralSweep: null, ScrewSweepDefinition: null,
                    DraftedSurface: null, NativeScrewProvenance: null, MassAttribute: null })
                return false;
            if (face.Plane is not null)
            {
                if (face.SurfaceLabel is not null || !TryReadPlanarRoundFace(body, side, tolerance, out var plane))
                    return false;
                planes.Add(plane);
                continue;
            }
            if (bore.HasValue || face.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 } label ||
                !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
                return false;
            bore = side.Face;
            hole = label;
        }
        if (planes.Count != 10 || bore is not { } boreId || hole is null ||
            body.Vertices.ToArray().Any(vertex => vertex.MassAttribute is not null))
            return false;
        var supports = planes.ToArray();
        var front = supports.Single(face => face.Id == a.Face);
        var roof = supports.Single(face => face.Id == b.Face);
        if (front.Uses.Length != 5)
            (front, roof) = (roof, front);
        if (front.Uses.Length != 5 || roof.Uses.Length != 6 ||
            !TryReadPlanarRoundCap(body, supports, front, roof, guide, first, out var far) ||
            !TryReadPlanarRoundCap(body, supports, front, roof, guide, last, out var near))
            return false;
        var down = roof.Inward;
        if (far.FirstEnd.OffsetFrom(Point(first)).Dot(down) < near.FirstEnd.OffsetFrom(Point(last)).Dot(down))
            (first, last, far, near) = (last, first, near, far);
        var origin = Point(first);
        var finish = Point(last);
        var across = front.Inward;
        if (!finish.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var along) ||
            Math.Abs(along.Dot(across)) > AngularRoundoff || Math.Abs(along.Dot(down)) > AngularRoundoff ||
            Math.Abs(across.Dot(down)) > AngularRoundoff || far.Face.Inward.Subtract(along).Length > AngularRoundoff ||
            near.Face.Inward.Add(along).Length > AngularRoundoff || hole.Frame.ZAxis.Cross(down).Length > AngularRoundoff ||
            ReadOpenRoundSide(front, roof, far.FirstEnd, far.SecondEnd, origin) != 1 ||
            ReadOpenRoundSide(front, roof, near.FirstEnd, near.SecondEnd, finish) != 1)
            return false;
        var depth = far.FirstEnd.OffsetFrom(origin).Dot(down);
        var step = near.FirstEnd.OffsetFrom(finish).Dot(down);
        var width = far.SecondEnd.OffsetFrom(origin).Dot(across);
        var pocket = near.SecondEnd.OffsetFrom(finish).Dot(across);
        var right = body.Vertices.ToArray().Max(vertex => vertex.Point.OffsetFrom(origin).Dot(along));
        var scale = body.Vertices.ToArray().Max(vertex => Math.Max(vertex.Point.MaximumMagnitude, vertex.Point.OffsetFrom(origin).Length));
        var proof = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(256) * Math.Max(1, scale));
        var room = 8 * Math.Max(tolerance, proof);
        if (!(step > room && depth - step > room && width - pocket > room &&
              Math.Min(depth, pocket) - radius > room && right - (length + 2 * hole.Radius) > room &&
              Math.Abs(radius - step) > room && proof > 0))
            return false;

        Point3d At(double x, double y, double z) => origin.Along(along, x).Along(across, y).Along(down, z);
        var leftAtStep = At(length, 0, step);
        var leftAtBase = At(length, 0, depth);
        var rightAtStep = At(length + 2 * hole.Radius, 0, step);
        var rightAtBase = At(length + 2 * hole.Radius, 0, depth);
        var holeCenter = hole.Frame.Origin.OffsetFrom(At(length + hole.Radius, 0, step));
        if (Math.Abs(holeCenter.Dot(along)) > proof || Math.Abs(holeCenter.Dot(across)) > proof)
            return false;

        // With these authored cycles the whole cutter corridor is covered on the roof and front.
        // The only curved owner is on the far side of the terminal plane and tangent along its left ruling.
        if (!Matches(roof, [origin, finish, At(length, pocket, 0), At(right, pocket, 0), At(right, width, 0), At(0, width, 0)]) ||
            !Matches(front, [leftAtStep, finish, origin, At(0, 0, depth), leftAtBase]) ||
            !Matches(far.Face, [origin, At(0, width, 0), At(0, width, depth), At(0, 0, depth)]) ||
            !Matches(near.Face, [finish, At(length, pocket, 0), At(length, pocket, step), leftAtStep]) ||
            Find([leftAtStep, At(length, pocket, step), At(right, pocket, step), At(right, 0, step), rightAtStep]) is not { } shelf ||
            Find([At(right, 0, step), At(right, pocket, step), At(right, pocket, 0), At(right, width, 0),
                At(right, width, depth), At(right, 0, depth)]) is null ||
            Find([rightAtBase, rightAtStep, At(right, 0, step), At(right, 0, depth)]) is null ||
            Find([At(0, width, 0), At(right, width, 0), At(right, width, depth), At(0, width, depth)]) is null ||
            Find([At(length, pocket, 0), At(right, pocket, 0), At(right, pocket, step), At(length, pocket, step)]) is null ||
            Find([At(0, 0, depth), At(0, width, depth), At(right, width, depth), At(right, 0, depth), rightAtBase, leftAtBase]) is null)
            return false;

        var lip = FindEdge(leftAtStep, At(length, pocket, step));
        var tangent = FindEdge(leftAtBase, leftAtStep);
        var opposite = FindEdge(rightAtBase, rightAtStep);
        var topArc = FindEdge(rightAtStep, leftAtStep);
        var baseArc = FindEdge(rightAtBase, leftAtBase);
        if (!body.GetFaceEdgeIds(boreId).ToHashSet().SetEquals([tangent, opposite, topArc, baseArc]) ||
            !HasOwners(tangent, front.Id, boreId) || !HasOwners(lip, near.Face.Id, shelf.Id))
            return false;
        foreach (var control in body.GetFace(boreId).Surface.ControlPoints)
            if (control.OffsetFrom(leftAtStep).Dot(along) < -proof)
                return false;
        foreach (var id in Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)))
        {
            token.ThrowIfCancellationRequested();
            var edge = body.GetEdge(id);
            if (edge.MassAttribute is not null || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: false, token))
                return false;
            if (id == topArc || id == baseArc)
            {
                var center = At(length + hole.Radius, 0, id == topArc ? step : depth);
                if (edge.CurveLabel is not Circle3d circle || !(Math.Abs(circle.Radius - hole.Radius) <= proof) ||
                    !Near(circle.Frame.Origin, center, proof) || circle.Frame.ZAxis.Cross(down).Length > AngularRoundoff ||
                    BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } rim ||
                    rim.ControlPoints.ToArray().Any(point => point.OffsetFrom(center).Dot(across) < -proof))
                    return false;
            }
            else if (edge.CurveLabel is not null || !FollowsBoxSegment(edge, Point(start), Point(end), proof))
                return false;
        }
        if (!body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        var sideEdge = body.GetEdge(near.FirstEdge);
        var stepVertex = sideEdge.StartVertex == last ? sideEdge.EndVertex : sideEdge.StartVertex;
        if (stepVertex is not { } atStep || !Near(Point(atStep), leftAtStep, proof))
            return false;
        stock = new(front, roof, shelf, far, near, boreId, lip, tangent, first, last, atStep, along, step, depth, pocket, proof);
        return true;

        Point3d Point(BrepVertexId id) => body.GetVertex(id).Point;

        bool Matches(PlanarTaperFace face, Point3d[] outline)
        {
            if (face.Corners.Length != outline.Length)
                return false;
            var originIndex = Array.FindIndex(face.Corners, point => Near(point, outline[0], proof));
            return originIndex >= 0 && (Follows(1) || Follows(-1));

            bool Follows(int direction) => Enumerable.Range(0, outline.Length).All(i =>
                Near(face.Corners[(originIndex + outline.Length + direction * i) % outline.Length], outline[i], proof));
        }

        PlanarTaperFace? Find(Point3d[] outline) => supports.SingleOrDefault(face => Matches(face, outline));

        BrepEdgeId FindEdge(Point3d firstPoint, Point3d lastPoint) => Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => body.GetEdge(id) is { StartVertex: { } startVertex, EndVertex: { } endVertex } &&
                (Near(Point(startVertex), firstPoint, proof) && Near(Point(endVertex), lastPoint, proof) ||
                 Near(Point(startVertex), lastPoint, proof) && Near(Point(endVertex), firstPoint, proof)));

        bool HasOwners(BrepEdgeId id, BrepFaceId firstOwner, BrepFaceId secondOwner) =>
            body.GetRadialEdgeUses(id) is [var firstUse, var secondUse] &&
            (firstUse.Face == firstOwner && secondUse.Face == secondOwner ||
             firstUse.Face == secondOwner && secondUse.Face == firstOwner);
    }

    private static bool TryBuildPocketHoleRibs(Brep body, double radius, double tolerance, PocketHoleStock stock, CancellationToken token,
        [NotNullWhen(true)] out PocketHoleRoundEnd? result)
    {
        result = null;
        var start = body.GetVertex(stock.FarCorner).Point;
        var finish = body.GetVertex(stock.NearCorner).Point;
        if (!TryBuildStraightBlendSection(stock.Front, stock.Roof, start, finish, stock.Axis, 1, radius, false,
                tolerance, out var section, out var label) || label is null)
            return false;
        var far = CutOpenRoundEnd(section, stock.Axis, stock.Far, start);
        var near = CutOpenRoundEnd(section, stock.Axis, stock.Near, finish);
        var overflow = radius > stock.StepDepth;
        var held = body.GetEdge(overflow ? stock.Tangent : stock.Near.FirstEdge);
        if (!IsOnSegment(far.ControlPoints[0], start, stock.Far.FirstEnd, tolerance) ||
            !IsOnSegment(far.ControlPoints[^1], start, stock.Far.SecondEnd, tolerance) ||
            !IsOnSegment(near.ControlPoints[^1], finish, stock.Near.SecondEnd, tolerance) ||
            held.StartVertex is not { } a || held.EndVertex is not { } b ||
            !IsOnSegment(near.ControlPoints[0], body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance))
            return false;
        double? crossing = null;
        if (overflow)
        {
            var at = body.GetVertex(stock.StepCorner).Point;
            if (near.IntersectPlane(new Plane3d(at, stock.Shelf.Inward)) is not [{ IsRange: false, Parameters.Min: var parameter }] ||
                !(near.DomainStart < parameter && parameter < near.DomainEnd))
                return false;
            var offset = radius - stock.StepDepth;
            var travel = radius - Math.Sqrt((radius - offset) * (radius + offset));
            if (!Near(near.Evaluate(parameter), at.Along(stock.Front.Inward, travel), tolerance / 8) ||
                !(travel > tolerance && travel < stock.PocketWidth))
                return false;
            crossing = parameter;
        }
        var surface = new BSplineSurface(1, section.Degree, [.. far.ControlPoints, .. near.ControlPoints],
            [0, 0, 1, 1], section.Knots, [.. section.Weights, .. section.Weights]);
        if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
            !ReadCapLift(far, stock.Far.Face.Id, out var farTrim, out var farDomain) ||
            !ReadCapLift(near, stock.Near.Face.Id, out var nearTrim, out var nearDomain))
            return false;
        result = new(far, near, surface, label, stock.Far.Face.Id, stock.Near.Face.Id, stock.Bore, stock.Tangent, stock.Lip,
            crossing, farTrim, nearTrim, farDomain, nearDomain);
        return true;

        bool ReadCapLift(BSplineCurve rib, BrepFaceId owner, [NotNullWhen(true)] out BSplineCurve? parameters, out Bounds2d bounds)
        {
            parameters = null;
            var face = body.GetFace(owner);
            var plane = face.Plane!;
            bounds = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
            var controls = new Point3d[rib.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var uv = plane.GetParameters(rib.ControlPoints[i]);
                bounds = bounds.Include(uv);
                controls[i] = new(uv.X, uv.Y, 0);
            }
            var lifted = BSplineCurve.FromControlNet(rib.Degree, controls, rib.Knots, rib.Weights);
            if (!rib.TryBoundLiftGap(lifted, plane.CreatePatch(bounds), out var gap, resolution: tolerance / 16,
                    sufficientBound: tolerance, cancellationToken: token) || gap > tolerance)
                return false;
            parameters = lifted;
            return true;
        }
    }

    private static bool TryClosePocketHoleRound(Brep body, BrepEdgeId guide, PocketHoleStock stock, PocketHoleRoundEnd ribs,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var overflow = ribs.ShelfStation.HasValue;
        var start = stock.FarCorner;
        var end = stock.NearCorner;
        var step = stock.StepCorner;
        var farRoof = new BrepVertexId(body.Vertices.Length);
        var nearRoof = new BrepVertexId(farRoof.Index + 1);
        var atShelf = new BrepVertexId(nearRoof.Index + 1);
        var vertices = body.Vertices.ToArray().ToList();
        vertices[start.Index] = new(ribs.FarRib.ControlPoints[0]);
        vertices[end.Index] = new(ribs.NearRib.ControlPoints[0]);
        vertices.Add(new(ribs.FarRib.ControlPoints[^1]));
        vertices.Add(new(ribs.NearRib.ControlPoints[^1]));
        if (ribs.ShelfStation is { } cut)
            vertices.Add(new(ribs.NearRib.Evaluate(cut)));

        var baseEdgeCount = body.Edges.Length;
        var topRail = new BrepEdgeId(baseEdgeCount);
        var farRib = new BrepEdgeId(baseEdgeCount + 1);
        var nearRib = new BrepEdgeId(baseEdgeCount + 2);
        var overflowRib = new BrepEdgeId(baseEdgeCount + 3);
        var lipPiece = new BrepEdgeId(baseEdgeCount + 4);
        var tangentPiece = stock.Near.FirstEdge;
        var edges = new BrepEdge[baseEdgeCount + (overflow ? 5 : 3)];
        body.Edges.CopyTo(edges);
        var supported = new HashSet<BrepEdgeId> { guide, topRail, farRib, nearRib };
        var clippedSources = new Dictionary<BrepEdgeId, BrepEdgeId>();
        if (!Clip(stock.Far.FirstEdge, start, start, stock.Far.FirstEdge) ||
            !Clip(stock.Far.SecondEdge, start, farRoof, stock.Far.SecondEdge) ||
            !Clip(stock.Near.SecondEdge, end, nearRoof, stock.Near.SecondEdge))
            return false;

        var surface = ribs.Band;
        var domain = surface.ActiveSurfaceBounds;
        var forward = body.GetEdge(guide).StartVertex == start;
        edges[guide.Index] = Rail(domain.V.Min, start, end);
        edges[topRail.Index] = Rail(domain.V.Max, farRoof, nearRoof);
        edges[farRib.Index] = Edge(ribs.FarRib, start, farRoof);
        if (ribs.ShelfStation is { } split)
        {
            var line = body.GetEdge(stock.Tangent);
            var other = line.StartVertex == step ? line.EndVertex : line.StartVertex;
            var lip = body.GetEdge(stock.Lip);
            var lipOther = lip.StartVertex == step ? lip.EndVertex : lip.StartVertex;
            if (other is not { } baseCorner || lipOther is not { } acrossCorner ||
                !Clip(stock.Tangent, step, end, stock.Tangent) || !Clip(stock.Tangent, baseCorner, end, tangentPiece) ||
                !Clip(stock.Lip, step, atShelf, stock.Lip) || !Clip(stock.Lip, acrossCorner, atShelf, lipPiece))
                return false;
            edges[overflowRib.Index] = Edge(ribs.NearRib.Extract(new(domain.V.Min, split)), end, atShelf);
            edges[nearRib.Index] = Edge(ribs.NearRib.Extract(new(split, domain.V.Max)), atShelf, nearRoof);
            supported.Add(overflowRib);
        }
        else
        {
            if (!Clip(stock.Near.FirstEdge, end, end, stock.Near.FirstEdge))
                return false;
            edges[nearRib.Index] = Edge(ribs.NearRib, end, nearRoof);
        }

        var loops = new BrepLoop[body.Loops.Length + (overflow ? 2 : 1)];
        body.Loops.CopyTo(loops);
        var roundLoop = new BrepLoopId(body.Loops.Length);
        var extraLoop = new BrepLoopId(roundLoop.Index + 1);
        var roundFace = new BrepFaceId(body.Faces.Length);
        var extraFace = new BrepFaceId(roundFace.Index + 1);
        if (!Rewrite(stock.Front.Id, remove: overflow ? tangentPiece : null) || !Rewrite(stock.Roof.Id, useTopRail: true) ||
            !Rewrite(stock.Far.Face.Id, insert: farRib) || !Rewrite(stock.Near.Face.Id, remove: overflow ? tangentPiece : null, insert: nearRib) ||
            overflow && (!Rewrite(stock.Shelf.Id, insert: lipPiece) || !Rewrite(stock.Bore, insert: tangentPiece)))
            return false;

        var nearMiddle = new Point2d(domain.U.Max, ribs.ShelfStation ?? domain.V.Min);
        var roundBoundary = new List<BrepEdgeUse>(5) { RoundUse(guide, !forward, domain.Min, new(domain.U.Max, domain.V.Min)) };
        if (overflow)
            roundBoundary.Add(RoundUse(overflowRib, false, new(domain.U.Max, domain.V.Min), nearMiddle));
        roundBoundary.Add(RoundUse(nearRib, false, nearMiddle, domain.Max));
        roundBoundary.Add(RoundUse(topRail, forward, domain.Max, new(domain.U.Min, domain.V.Max)));
        roundBoundary.Add(RoundUse(farRib, true, new(domain.U.Min, domain.V.Max), domain.Min));
        loops[roundLoop.Index] = new(roundBoundary.ToArray());
        BrepFace? overflowCap = null;
        if (overflow)
        {
            var nearFace = body.GetFace(stock.Near.Face.Id);
            var plane = nearFace.Plane!;
            var tangentTrim = ProjectPlane(nearFace, edges[tangentPiece.Index]);
            var capDomain = ribs.NearDomain;
            var padU = OpenChartRoundoff(capDomain.U);
            var padV = OpenChartRoundoff(capDomain.V);
            // The projected rational ruling can touch the lower chart boundary within arithmetic
            // roundoff. Enclose its active control hull without moving the plane or its trim.
            foreach (var point in tangentTrim.ControlPoints)
                capDomain = capDomain.Include(new(point.X - padU, point.Y - padV))
                    .Include(new(point.X + padU, point.Y + padV));
            overflowCap = new(plane, capDomain, [extraLoop]);
            var first = vertices[end.Index].Point;
            var pos = vertices[atShelf.Index].Point.OffsetFrom(first).Cross(vertices[step.Index].Point.OffsetFrom(first)).Dot(plane.Normal) > 0;
            var originalNear = body.GetLoop(body.GetFace(stock.Near.Face.Id).Loops[0]);
            var nearLip = originalNear.Edges.ToArray().Single(use => use.Edge == stock.Lip);
            var boundary = new BrepEdgeUse[] { Use(overflowRib, end, overflowCap),
                new(lipPiece, edges[lipPiece.Index].EndVertex == atShelf, Retain(nearLip.ParameterCurve, lipPiece)),
                new(tangentPiece, edges[tangentPiece.Index].EndVertex == step, tangentTrim) };
            if (!pos)
            {
                Array.Reverse(boundary);
                for (var i = 0; i < boundary.Length; i++)
                    boundary[i] = boundary[i] with { IsReversed = !boundary[i].IsReversed };
            }
            loops[extraLoop.Index] = new(boundary);
        }

        var shells = body.Shells.ToArray();
        bool? material = null;
        var extraReverse = false;
        for (var i = 0; i < shells.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var shell = shells[i];
            var side = !Direction(shell, stock.Front.Id, guide);
            if (Direction(shell, stock.Roof.Id, topRail) != side || Direction(shell, stock.Far.Face.Id, farRib) != side ||
                Direction(shell, stock.Near.Face.Id, nearRib) == side)
                return false;
            var capSide = false;
            if (overflow)
            {
                capSide = Direction(shell, stock.Bore, tangentPiece) == Traversal(extraLoop, tangentPiece);
                if (Direction(shell, stock.Shelf.Id, lipPiece) == (capSide ^ Traversal(extraLoop, lipPiece)) ||
                    side == (capSide ^ Traversal(extraLoop, overflowRib)))
                    return false;
            }
            if (!body.GetRegion(shell.Region).IsVoid)
                (material, extraReverse) = (side, capSide);
            var additions = overflow ? new BrepFaceUse[] { new(roundFace, side), new(extraFace, capSide) } : [new(roundFace, side)];
            shells[i] = new(shell.Region, [.. shell.Faces, .. additions], shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (material is not { } inward)
            return false;
        var faces = body.Faces.ToArray().ToList();
        faces.Add(new(surface, [roundLoop], inward, surfaceLabel: ribs.Label));
        if (overflowCap is not null)
            faces.Add(overflowCap.WithLoops([extraLoop], extraReverse));

        var radials = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < baseEdgeCount; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == guide || overflow && id == tangentPiece || body.GetAuthoredRadialUses(i) is not { } prior)
                continue;
            radials[i] = Array.ConvertAll(prior, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var slot = Enumerable.Range(0, loop.TrimCount).Single(j => loop.GetTrim(j).Edge == id && loop.GetTrim(j).IsReversed == use.IsUpper);
                return use with { TrimIndex = slot };
            });
        }
        var faceArray = faces.ToArray();
        var regions = body.Regions.ToArray();
        var candidate = new Brep(vertices.ToArray(), edges, loops, faceArray, shells, regions, radials, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        BrepVertexId[] generated = overflow ? [start, end, farRoof, nearRoof, atShelf] : [start, end, farRoof, nearRoof];
        if (!TryCoverTaperedWedgeRoundoff(candidate, generated, stock.Roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faceArray, shells, regions, radials, tolerance: body.Tolerance).ReanchorAuthoredRadialUses(token);
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in supported)
            if (!HasCertifiedTwoOwnerTrims(candidate, id, tolerance, requireSameClock: true, token))
                return false;
        result = candidate;
        return true;

        bool Clip(BrepEdgeId id, BrepVertexId oldEndpoint, BrepVertexId newEndpoint, BrepEdgeId destination)
        {
            var source = body.GetEdge(id);
            var contact = vertices[newEndpoint.Index].Point;
            token.ThrowIfCancellationRequested();
            BrepEdge clipped;
            if (id == stock.Tangent || id == stock.Lip)
            {
                // The bore ruling and the lip can both have a longer authored carrier than their edge.
                // Keep both pieces on that carrier and restrict the existing owner traces to the same windows.
                if (body.ClosestPointOnEdge(id, contact, 0) is not { EdgeParameter: { } station, Distance: var distance } ||
                    !(distance <= tolerance / 8 && source.Interval.Min < station && station < source.Interval.Max))
                    return false;
                var range = source.StartVertex == oldEndpoint ? new ParameterInterval(station, source.Interval.Max) :
                    new(source.Interval.Min, station);
                clipped = source with { Interval = range };
            }
            else if (!TryClipSteppedWallLine(source, oldEndpoint, contact, out clipped) ||
                clipped.Curve is not BSplineCurve form || !ReadInnerLPrismAffineForm(source.Curve, source.Interval)
                    .TryBoundCorrespondenceGap(clipped.Interval, form, clipped.Interval, out var gap, cancellationToken: token) || gap > tolerance)
                return false;
            edges[destination.Index] = source.StartVertex == oldEndpoint ? clipped with { StartVertex = newEndpoint } :
                clipped with { EndVertex = newEndpoint };
            clippedSources.Add(destination, id);
            supported.Add(destination);
            return true;
        }

        bool Rewrite(BrepFaceId owner, BrepEdgeId? remove = null, BrepEdgeId? insert = null, bool useTopRail = false)
        {
            var face = body.GetFace(owner);
            var loop = face.Loops[0];
            var original = body.GetLoop(loop);
            var uses = new List<BrepEdgeUse>(original.TrimCount + 1);
            foreach (var use in original.Edges)
            {
                if (use.Edge == remove)
                    continue;
                var id = useTopRail && use.Edge == guide ? topRail : use.Edge;
                var parameters = clippedSources.ContainsKey(id) ? Retain(use.ParameterCurve, id) :
                    id == guide || id == topRail ? ProjectPlane(face, edges[id.Index]) : use.ParameterCurve;
                uses.Add(new(id, use.IsReversed, parameters));
            }
            var boundary = new List<BrepEdgeUse>(uses.Count + 1);
            var installed = false;
            for (var i = 0; i < uses.Count; i++)
            {
                var use = uses[i];
                boundary.Add(use);
                var tail = Endpoint(use, tail: true);
                var head = Endpoint(uses[(i + 1) % uses.Count], tail: false);
                if (tail == head)
                    continue;
                if (installed || insert is not { } newEdge || tail is not { } from || head is not { } to ||
                    !Connects(edges[newEdge.Index], from, to))
                    return false;
                if (clippedSources.TryGetValue(newEdge, out var sourceId))
                {
                    var sourceUse = original.Edges.ToArray().Single(item => item.Edge == sourceId);
                    boundary.Add(new(newEdge, edges[newEdge.Index].EndVertex == from, Retain(sourceUse.ParameterCurve, newEdge)));
                }
                else
                    boundary.Add(Use(newEdge, from, face));
                installed = true;
            }
            if (installed != insert.HasValue || boundary.Count < 3)
                return false;
            loops[loop.Index] = new(boundary.ToArray());
            return true;
        }

        ICurve3d Retain(ICurve3d source, BrepEdgeId id) => new BoundedUvCurve(source is BoundedUvCurve bounded ? bounded.Source : source,
            edges[id.Index].Interval);
        BrepEdgeUse Use(BrepEdgeId id, BrepVertexId from, BrepFace face) =>
            new(id, edges[id.Index].EndVertex == from, ProjectPlane(face, edges[id.Index]));
        BrepVertexId? Endpoint(BrepEdgeUse use, bool tail) =>
            tail != use.IsReversed ? edges[use.Edge.Index].EndVertex : edges[use.Edge.Index].StartVertex;
        bool Direction(BrepShell shell, BrepFaceId owner, BrepEdgeId edge) =>
            shell.Faces.ToArray().Single(use => use.Face == owner).IsReversed ^ Traversal(body.GetFace(owner).Loops[0], edge);
        bool Traversal(BrepLoopId loop, BrepEdgeId edge) => loops[loop.Index].Edges.ToArray().Single(use => use.Edge == edge).IsReversed;

        BrepEdge Rail(double v, BrepVertexId a, BrepVertexId b)
        {
            var curve = surface.CreateIsoCurveAtV(v);
            return forward ? Edge(curve, a, b) : Edge(curve.Reverse(), b, a);
        }

        BrepEdgeUse RoundUse(BrepEdgeId id, bool reversed, Point2d first, Point2d last)
        {
            var range = edges[id.Index].Interval;
            return new(id, reversed, new BSplineCurve2d(1, reversed ? [last, first] : [first, last],
                [range.Min, range.Min, range.Max, range.Max]));
        }

        static BrepEdge Edge(BSplineCurve curve, BrepVertexId first, BrepVertexId last) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), first, last);
        static bool Connects(BrepEdge edge, BrepVertexId first, BrepVertexId last) =>
            edge.StartVertex == first && edge.EndVertex == last || edge.StartVertex == last && edge.EndVertex == first;
    }

    private static bool HasCertifiedTwoOwnerTrims(Brep body, BrepEdgeId edge, double tolerance, bool requireSameClock,
        CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var uses = body.GetRadialEdgeUses(edge);
        if (uses is not [var first, var second] || first.Face == second.Face)
            return false;
        var window = body.GetEdge(edge).Interval;
        foreach (var use in uses)
        {
            var loop = body.GetFace(use.Face).Loops[use.LoopIndex];
            var trim = body.GetLoop(loop).GetTrim(use.TrimIndex);
            if (trim.Edge != edge || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } parameter ||
                !(parameter.DomainStart <= window.Min && window.Max <= parameter.DomainEnd) ||
                requireSameClock && !window.HasSameBounds(parameter.DomainStart, parameter.DomainEnd))
                return false;
        }
        return body.TryBoundEdgeTrimGap(edge, tolerance, out _, token);
    }
}
