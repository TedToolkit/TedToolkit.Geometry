// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rounded corner foot and fixed polar sweep of SolidCore #18461.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record RoundUnderBoxCornerArm(BrepEdgeId Guide, BrepFaceId Wall, BSplineSurface Surface,
        IBrepFaceLabel Label, ICurve3d FloorTrim, ICurve3d WallTrim);

    internal sealed record RoundUnderBoxCornerClip(BrepEdgeId Edge, BrepVertexId OriginalVertex, ParameterInterval Retained,
        Point3d Contact);

    internal sealed record RoundUnderBoxCornerEnd(BrepVertexId Vertex, BrepFaceId Face, BSplineCurve Section,
        RoundUnderBoxCornerClip Floor, RoundUnderBoxCornerClip Wall, ICurve3d FaceTrim);

    internal sealed record RoundUnderBoxCornerJoint(BrepVertexId Vertex, BSplineCurve Section, RoundUnderBoxCornerClip Upright);

    internal sealed record RoundUnderBoxCornerSite(BrepFaceId Floor, RoundUnderBoxCornerArm[] Arms,
        RoundUnderBoxCornerEnd Start, RoundUnderBoxCornerEnd End,
        RoundUnderBoxCornerJoint FirstJoint, RoundUnderBoxCornerJoint LastJoint, double SourceRoundoff);

    internal static bool TryRoundUnderBoxCorner(Brep body, ReadOnlySpan<BrepEdgeId> selection, double radius,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] added)
    {
        rounded = null;
        added = [];
        if (!TryPrepareRoundUnderBoxCorner(body, selection, radius, tolerance, token, out var site) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        try
        {
            if (!TrySewRoundUnderBoxCorner(body, site, tolerance, token, out rounded))
                return false;
            added = new BrepFaceId[selection.Length];
            for (var i = 0; i < added.Length; i++)
            {
                var pick = selection[i];
                added[i] = new(body.Faces.Length + Array.FindIndex(site.Arms, arm => arm.Guide == pick));
            }
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            rounded = null;
            added = [];
            return false;
        }
    }

    private static bool TrySewRoundUnderBoxCorner(Brep source, RoundUnderBoxCornerSite site, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        BrepVertexId[] floorIds = [site.Start.Vertex, site.FirstJoint.Vertex, site.LastJoint.Vertex, site.End.Vertex];
        var wallIds = Enumerable.Range(source.Vertices.Length, 4).Select(index => new BrepVertexId(index)).ToArray();
        var railIds = Enumerable.Range(source.Edges.Length, 3).Select(index => new BrepEdgeId(index)).ToArray();
        var ribIds = Enumerable.Range(source.Edges.Length + 3, 4).Select(index => new BrepEdgeId(index)).ToArray();
        var faceIds = Enumerable.Range(source.Faces.Length, 3).Select(index => new BrepFaceId(index)).ToArray();
        var vertices = new BrepVertex[source.Vertices.Length + 4];
        var edges = new BrepEdge[source.Edges.Length + 7];
        var loops = new BrepLoop[source.Loops.Length + 3];
        var faces = new BrepFace[source.Faces.Length + 3];
        source.Vertices.CopyTo(vertices);
        source.Edges.CopyTo(edges);
        source.Loops.CopyTo(loops);
        source.Faces.CopyTo(faces);
        BSplineCurve[] ribs = [site.Start.Section, site.FirstJoint.Section, site.LastJoint.Section, site.End.Section];
        Point3d[] floorContacts = [site.Start.Floor.Contact, ribs[1].ControlPoints[0], ribs[2].ControlPoints[0], site.End.Floor.Contact];
        Point3d[] wallContacts = [site.Start.Wall.Contact, site.FirstJoint.Upright.Contact,
            site.LastJoint.Upright.Contact, site.End.Wall.Contact];
        for (var i = 0; i < floorIds.Length; i++)
        {
            if (source.GetVertex(floorIds[i]).MassAttribute.HasValue)
                return false;
            vertices[floorIds[i].Index] = source.GetVertex(floorIds[i]) with { Point = floorContacts[i] };
            vertices[wallIds[i].Index] = new(wallContacts[i]);
            edges[ribIds[i].Index] = Edge(ribs[i], floorIds[i], wallIds[i]);
        }

        var shortened = new Dictionary<BrepEdgeId, ParameterInterval>();
        if (!Clip(site.Start.Floor, floorIds[0]) || !Clip(site.Start.Wall, wallIds[0]) ||
            !Clip(site.FirstJoint.Upright, wallIds[1]) || !Clip(site.LastJoint.Upright, wallIds[2]) ||
            !Clip(site.End.Floor, floorIds[3]) || !Clip(site.End.Wall, wallIds[3]))
            return false;
        for (var i = 0; i < site.Arms.Length; i++)
        {
            var arm = site.Arms[i];
            var original = source.GetEdge(arm.Guide);
            var floorRail = arm.Surface.CreateIsoCurveAtV(0);
            var wallRail = arm.Surface.CreateIsoCurveAtV(1);
            edges[arm.Guide.Index] = Edge(floorRail, floorIds[i], floorIds[i + 1]) with
            {
                Tolerance = original.Tolerance,
                RayTraversalIsReversed = original.RayTraversalIsReversed ^ (original.StartVertex != floorIds[i]),
            };
            edges[railIds[i].Index] = Edge(wallRail, wallIds[i], wallIds[i + 1]);
            var id = new BrepLoopId(source.Loops.Length + i);
            var u = arm.Surface.ActiveSurfaceBounds.U;
            loops[id.Index] = new BrepLoop(new BrepEdgeUse[]
            {
                new(arm.Guide, false, Trim(u.Min, 0, u.Max, 0, u)),
                new(ribIds[i + 1], false, Trim(u.Max, 0, u.Max, 1, new(0, 1))),
                new(railIds[i], true, Trim(u.Min, 1, u.Max, 1, u)),
                new(ribIds[i], true, Trim(u.Min, 0, u.Min, 1, new(0, 1))),
            });
        }

        var edited = site.Arms.Select(arm => arm.Wall).Append(site.Floor).Append(site.Start.Face).Append(site.End.Face);
        foreach (var face in edited)
            if (!Rewrite(face))
                return false;
        var shells = source.Shells.ToArray();
        bool? materialReverse = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reverse = !Direction(shell, site.Floor, site.Arms[0].Guide);
            for (var arm = 0; arm < site.Arms.Length; arm++)
                if (Direction(shell, site.Floor, site.Arms[arm].Guide) == reverse ||
                    Direction(shell, site.Arms[arm].Wall, railIds[arm]) != reverse)
                    return false;
            if (Direction(shell, site.Start.Face, ribIds[0]) != reverse || Direction(shell, site.End.Face, ribIds[^1]) == reverse)
                return false;
            if (!source.GetRegion(shell.Region).IsVoid)
                materialReverse = reverse;
            shells[i] = new(shell.Region, [.. shell.Faces, .. faceIds.Select(id => new BrepFaceUse(id, reverse))],
                shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (materialReverse is not { } material)
            return false;
        for (var i = 0; i < faces.Length - source.Faces.Length; i++)
            faces[faceIds[i].Index] = new(site.Arms[i].Surface, [new(source.Loops.Length + i)], material,
                surfaceLabel: site.Arms[i].Label);

        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < source.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (site.Arms.Any(arm => arm.Guide == id) || source.GetAuthoredRadialUses(i) is not { } old)
                continue;
            radial[i] = Array.ConvertAll(old, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var at = Enumerable.Range(0, loop.TrimCount).Single(index => loop.GetTrim(index) is { } trim &&
                    trim.Edge == id && trim.IsReversed == use.IsUpper);
                return use with { TrimIndex = at };
            });
        }
        var regions = source.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: source.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [.. floorIds, .. wallIds], site.SourceRoundoff, out var covered))
            return false;
        foreach (var id in floorIds)
            covered[id.Index] = covered[id.Index] with { Tolerance = Math.Max(covered[id.Index].Tolerance, source.GetVertex(id).Tolerance) };
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: source.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        foreach (var id in shortened.Keys.Concat(railIds).Concat(ribIds).Concat(site.Arms.Select(arm => arm.Guide)))
        {
            token.ThrowIfCancellationRequested();
            if (!Lift(id))
                return false;
        }
        if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        return true;

        bool Clip(RoundUnderBoxCornerClip cut, BrepVertexId target)
        {
            if (!shortened.TryAdd(cut.Edge, cut.Retained))
                return false;
            var edge = source.GetEdge(cut.Edge);
            edges[cut.Edge.Index] = (edge with
            {
                Interval = cut.Retained,
                StartVertex = edge.StartVertex == cut.OriginalVertex ? target : edge.StartVertex,
                EndVertex = edge.EndVertex == cut.OriginalVertex ? target : edge.EndVertex,
            }).WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
            return true;
        }

        bool Rewrite(BrepFaceId face)
        {
            var loop = source.GetFace(face).Loops[0];
            var old = source.GetLoop(loop);
            var end = face == site.Start.Face ? site.Start : face == site.End.Face ? site.End : null;
            var trimmed = new List<BrepTrim>(old.TrimCount + (end is null ? 0 : 1));
            var replacementCount = 0;
            for (var i = 0; i < old.TrimCount; i++)
            {
                var use = old.GetTrim(i);
                if (use.Edge is not { } id)
                    return false;
                var armIndex = Array.FindIndex(site.Arms, arm => id == arm.Guide);
                var edge = source.GetEdge(id);
                if (armIndex >= 0)
                {
                    var arm = site.Arms[armIndex];
                    if (face != site.Floor && face != arm.Wall)
                        return false;
                    trimmed.Add(use with
                    {
                        Edge = face == site.Floor ? id : railIds[armIndex],
                        IsReversed = use.IsReversed ^ (edge.StartVertex != floorIds[armIndex]),
                        ParameterCurve = face == site.Floor ? arm.FloorTrim : arm.WallTrim,
                    });
                    replacementCount++;
                }
                else if (shortened.TryGetValue(id, out var interval))
                {
                    var basis = use.ParameterCurve is BoundedUvCurve window ? window.Source : use.ParameterCurve;
                    trimmed.Add(use with { ParameterCurve = new BoundedUvCurve(basis, interval) });
                }
                else
                    trimmed.Add(use);

                if (end is null || (use.IsReversed ? edge.StartVertex : edge.EndVertex) != end.Vertex)
                    continue;
                var next = old.GetTrim((i + 1) % old.TrimCount);
                var fromFloor = id == end.Floor.Edge && next.Edge == end.Wall.Edge;
                if (!fromFloor && (id != end.Wall.Edge || next.Edge != end.Floor.Edge))
                    return false;
                trimmed.Add(new(face == site.Start.Face ? ribIds[0] : ribIds[^1], null, !fromFloor, end.FaceTrim));
                replacementCount++;
            }
            if (replacementCount != (face == site.Floor ? 3 : 1))
                return false;
            loops[loop.Index] = new(trimmed.ToArray());
            return true;
        }

        bool Direction(BrepShell shell, BrepFaceId id, BrepEdgeId edge)
        {
            var use = shell.Faces.ToArray().Single(face => face.Face == id);
            var loop = loops[source.GetFace(id).Loops[0].Index];
            var edgeUse = loop.Edges.ToArray().Single(found => found.Edge == edge);
            return use.IsReversed ^ edgeUse.IsReversed;
        }

        bool Lift(BrepEdgeId id)
        {
            if (candidate.GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face)
                return false;
            var edge = candidate.GetEdge(id);
            var held = shortened.TryGetValue(id, out var clock);
            if (held)
            {
                var original = source.GetEdge(id);
                if (edge.Interval != clock || !clock.IsContainedBy(original.Interval) ||
                    !ReferenceEquals(edge.Curve, original.Curve) || edge.RayTraversalIsReversed != original.RayTraversalIsReversed)
                    return false;
            }
            foreach (var use in candidate.GetRadialEdgeUses(id))
            {
                var owner = candidate.GetFace(use.Face);
                var trim = candidate.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (trim.Edge != id || trim.IsReversed != use.IsUpper ||
                    !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;
                var basis = trim.ParameterCurve is BoundedUvCurve window ? window.Source : trim.ParameterCurve;
                if (held ? !KeepsOriginalLift(id, use, owner, basis) :
                    !WithinRoundUnderBoxCornerLift(owner, edge.Curve, basis, edge.Interval, tolerance, token))
                    return false;
            }
            return true;
        }

        bool KeepsOriginalLift(BrepEdgeId id, BrepEdgeUseReference use, BrepFace owner, ICurve3d basis)
        {
            // Preparation proved both original trims over the complete source edge.
            // On an exact retained subinterval the unchanged authored lift has the same bound.
            var oldOwner = source.GetFace(use.Face);
            if (!ReferenceEquals(oldOwner.Surface, owner.Surface) || oldOwner.ModeledDomain != owner.ModeledDomain)
                return false;
            foreach (var prior in source.GetRadialEdgeUses(id))
            {
                if (prior.Face != use.Face || prior.LoopIndex != use.LoopIndex || prior.IsUpper != use.IsUpper)
                    continue;
                var original = source.GetLoop(oldOwner.Loops[prior.LoopIndex]).GetTrim(prior.TrimIndex);
                var authored = original.ParameterCurve is BoundedUvCurve window ? window.Source : original.ParameterCurve;
                return original.Edge == id && original.IsReversed == use.IsUpper && ReferenceEquals(authored, basis);
            }
            return false;
        }

        static BrepEdge Edge(BSplineCurve curve, BrepVertexId start, BrepVertexId end) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), start, end);

        static BSplineCurve Trim(double u, double v, double toU, double toV, ParameterInterval clock) =>
            new LineSegment3d(new(u, v, 0), new(toU, toV, 0)).ToBSplineCurve().Reparameterize(clock);
    }

    internal static bool TryPrepareRoundUnderBoxCorner(Brep body, ReadOnlySpan<BrepEdgeId> selection, double radius,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out RoundUnderBoxCornerSite? prepared)
    {
        prepared = null;
        token.ThrowIfCancellationRequested();
        if (selection.Length != 3 || (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length,
                body.Shells.Length, body.Regions.Length) != (10, 21, 13, 10, 2, 2) ||
            !(tolerance > 0 && double.IsFinite(tolerance) && radius > 32 * tolerance && double.IsFinite(radius)) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;
        var chosen = selection.ToArray();
        if (chosen.Distinct().Count() != 3 || chosen.Any(id => (uint)id.Index >= (uint)body.Edges.Length))
            return false;
        try
        {
            return TryReadRoundUnderBoxCorner(body, chosen, radius, tolerance, token, out prepared);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadRoundUnderBoxCorner(Brep body, BrepEdgeId[] chosen, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out RoundUnderBoxCornerSite? prepared)
    {
        prepared = null;
        var curved = chosen.Where(id => body.GetEdge(id).Curve is not LineSegment3d).ToArray();
        if (curved is not [var arcGuide] || body.GetEdge(arcGuide) is not { StartVertex: { } a, EndVertex: { } b } arc ||
            a == b || body.GetRadialEdgeUses(arcGuide) is not [var firstArcUse, var lastArcUse] ||
            firstArcUse.Face == lastArcUse.Face)
            return false;
        var ends = chosen.Where(id => id != arcGuide).ToArray();
        var firstCandidates = ends.Where(id => Incident(id, a)).ToArray();
        if (firstCandidates is not [var first] || Incident(first, b))
            return false;
        var last = ends.Single(id => id != first);
        if (!Incident(last, b) || Incident(last, a) ||
            !ReadOtherVertex(first, a, out var start) || !ReadOtherVertex(last, b, out var end) || start == end)
            return false;
        var floorCandidates = new[] { firstArcUse.Face, lastArcUse.Face }.Where(id =>
            body.GetFaceEdgeIds(id).Contains(first) && body.GetFaceEdgeIds(id).Contains(last)).ToArray();
        if (floorCandidates is not [var floorId])
            return false;
        var wallId = firstArcUse.Face == floorId ? lastArcUse.Face : firstArcUse.Face;
        var wall = body.GetFace(wallId);
        if (wall is not { SurfaceLabel: CylinderFaceLabel cylinder, MassAttribute: null, Loops.Length: 1 } ||
            wall.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 3, ControlPointCountV: 2 } ||
            !(cylinder.Radius - radius > 32 * tolerance) || !wall.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
            !ReadOwner(first, floorId, out var firstWall) || !ReadOwner(last, floorId, out var lastWall) || firstWall == lastWall ||
            !ReadPlane(floorId, out var floor) || !ReadPlane(firstWall, out var sideA) || !ReadPlane(lastWall, out var sideB))
            return false;

        var bottom = body.GetVertex(a).Point;
        var topOfArc = body.GetVertex(b).Point;
        var atStart = body.GetVertex(start).Point;
        var atEnd = body.GetVertex(end).Point;
        var worldScale = Math.Max(1, body.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude));
        var roundoff = Math.Min(tolerance / 64, Math.BitIncrement(CertifiedGeometry.Gamma(256) * worldScale));
        var axis = cylinder.Frame.ZAxis;
        if (axis.Cross(floor.Inward).Length > AngularRoundoff ||
            Math.Abs(sideA.Inward.Dot(floor.Inward)) > AngularRoundoff ||
            Math.Abs(sideB.Inward.Dot(floor.Inward)) > AngularRoundoff ||
            Math.Abs(sideB.Inward.Dot(sideA.Inward)) > AngularRoundoff ||
            !TryReadOpenCircle(arc, tolerance / 16, out var oldArc, out var oldSweep) ||
            Math.Abs(oldArc.Radius - cylinder.Radius) > roundoff ||
            Math.Abs(oldSweep - Math.PI / 2) > Math.Max(AngularRoundoff, roundoff / cylinder.Radius) ||
            !CurveGapQueries.TryBoundPointDistance(oldArc.Center, ProjectToAxis(bottom), out var centerGap) || centerGap > roundoff)
            return false;
        var radialA = bottom.OffsetFrom(ProjectToAxis(bottom));
        var radialB = topOfArc.OffsetFrom(ProjectToAxis(topOfArc));
        if (radialA.Add(sideA.Inward.Scale(cylinder.Radius)).Length > roundoff ||
            radialB.Add(sideB.Inward.Scale(cylinder.Radius)).Length > roundoff)
            return false;

        foreach (var id in chosen)
        {
            token.ThrowIfCancellationRequested();
            if (body.GetEdge(id) is not { MassAttribute: null, CurveLabel: null } ||
                !HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token))
                return false;
        }
        var floorSupport = SupportOn(floor);
        var signedSweep = Math.CopySign(Math.PI / 2, radialA.Cross(radialB).Dot(axis));
        if (!TryCreateStraightRound(floorSupport, SupportOn(sideA), atStart, bottom, out var firstPatch, tolerance) ||
            !TryCreateStraightRound(floorSupport, SupportOn(sideB), topOfArc, atEnd, out var lastPatch, tolerance) ||
            !TryCreateCircularRound(floorSupport, new(new CylinderSurface3d(cylinder.Frame, cylinder.Radius), -radius),
                bottom, signedSweep, out var circularPatch, tolerance) ||
            Math.Abs(circularPatch.Centerline.Circle.Radius - (cylinder.Radius - radius)) > roundoff ||
            !TryReadOpenCap(body, floorId, firstWall, first, start, out var startSite) ||
            !TryReadOpenCap(body, floorId, lastWall, last, end, out var endSite) || startSite.Id == endSite.Id ||
            !TryReadOpenCap(body, floorId, firstWall, first, a, out var joinA) || joinA.Id != wallId || joinA.First != arcGuide ||
            !TryReadOpenCap(body, floorId, lastWall, last, b, out var joinB) || joinB.Id != wallId || joinB.First != arcGuide)
            return false;

        // The polar angle comes from the original full-size quarter. Its retained
        // parameter interval still belongs to the original E3 support and both new rails.
        var curve = circularPatch.Surface.Reparameterize(new Bounds2d(arc.Interval, new ParameterInterval(0, 1)));
        var lead = firstPatch.Surface;
        var tail = lastPatch.Surface;
        var jointA = curve.CreateIsoCurveAtU(arc.Interval.Min);
        var jointB = curve.CreateIsoCurveAtU(arc.Interval.Max);
        var section = new ParameterInterval(0, 1);
        if (!jointA.TryBoundCorrespondenceGap(section, lead.CreateIsoCurveAtU(lead.DomainU.End), section, out var leftJoin,
                cancellationToken: token) || leftJoin > roundoff ||
            !jointB.TryBoundCorrespondenceGap(section, tail.CreateIsoCurveAtU(tail.DomainU.Start), section, out var rightJoin,
                cancellationToken: token) || rightJoin > roundoff ||
            !TryClipRoundUnderBoxCornerEdge(body, joinA.Second, a, jointA.ControlPoints[^1], radius, roundoff, token, out var uprightA) ||
            !TryClipRoundUnderBoxCornerEdge(body, joinB.Second, b, jointB.ControlPoints[^1], radius, roundoff, token, out var uprightB) ||
            !ReadEnd(startSite, start, atStart, lead.CreateIsoCurveAtU(lead.DomainU.Start), sideA, out var firstEnd) ||
            !ReadEnd(endSite, end, atEnd, tail.CreateIsoCurveAtU(tail.DomainU.End), sideB, out var lastEnd))
            return false;

        var heldFaces = new[] { floorId, firstWall, wallId, lastWall, firstEnd.Face, lastEnd.Face };
        if (heldFaces.Distinct().Count() != 6 || !ClearsUpperSupports() ||
            !TryReadRoundUnderBoxCornerWallTrim(body, wallId, arcGuide, a, uprightA, uprightB, roundoff, out var wallTrim) ||
            !PrepareArm(first, sideA.Id, lead, new CylinderFaceLabel(firstPatch.Cylinder.Frame, radius), sideA, null, out var leading) ||
            !PrepareArm(arcGuide, wallId, curve, circularPatch.SurfaceLabel, null, wallTrim, out var middle) ||
            !PrepareArm(last, sideB.Id, tail, new CylinderFaceLabel(lastPatch.Cylinder.Frame, radius), sideB, null, out var trailing))
            return false;
        prepared = new(floorId, [leading, middle, trailing], firstEnd, lastEnd, new(a, jointA, uprightA),
            new(b, jointB, uprightB), roundoff);
        return true;

        bool Incident(BrepEdgeId id, BrepVertexId vertex) => body.GetEdge(id).StartVertex == vertex || body.GetEdge(id).EndVertex == vertex;

        bool ReadOtherVertex(BrepEdgeId id, BrepVertexId vertex, out BrepVertexId other)
        {
            var edge = body.GetEdge(id);
            var opposite = edge.StartVertex == vertex ? edge.EndVertex : edge.StartVertex;
            other = opposite.GetValueOrDefault();
            return opposite.HasValue && other != vertex;
        }

        bool ReadOwner(BrepEdgeId id, BrepFaceId common, out BrepFaceId owner)
        {
            owner = default;
            var radial = body.GetRadialEdgeUses(id);
            if (radial is not [var left, var right] || left.Face == right.Face || left.Face != common && right.Face != common)
                return false;
            owner = left.Face == common ? right.Face : left.Face;
            return true;
        }

        bool ReadPlane(BrepFaceId id, [NotNullWhen(true)] out PlanarTaperFace? plane)
        {
            plane = null;
            if (body.GetFace(id) is not { SurfaceLabel: null, MassAttribute: null, ProceduralBlend: null })
                return false;
            foreach (var shell in body.Shells)
                if (!body.GetRegion(shell.Region).IsVoid)
                    foreach (var use in shell.Faces)
                        if (use.Face == id)
                            return TryReadPlanarRoundFace(body, use, tolerance, out plane);
            return false;
        }

        Point3d ProjectToAxis(Point3d point) => cylinder.Frame.Origin.Along(axis, point.OffsetFrom(cylinder.Frame.Origin).Dot(axis));
        RollingBallSupport SupportOn(PlanarTaperFace face)
        {
            var plane = OpenBlendPlane(face.Chart);
            return new(plane, Math.CopySign(radius, plane.Normal.Dot(face.Inward)));
        }

        bool ReadEnd(OpenCapSite endSite, BrepVertexId vertex, Point3d corner, BSplineCurve rib, PlanarTaperFace side,
            [NotNullWhen(true)] out RoundUnderBoxCornerEnd? preparedEnd)
        {
            preparedEnd = null;
            var from = rib.ControlPoints[0];
            var to = rib.ControlPoints[^1];
            if (!ReadPlane(endSite.Id, out var cap) || Math.Abs(cap.Inward.Dot(floor.Inward)) > AngularRoundoff ||
                Math.Abs(cap.Inward.Dot(side.Inward)) > AngularRoundoff ||
                ReadOpenRoundSide(floor, side, endSite.FirstEnd, endSite.SecondEnd, corner) != 1 ||
                !FitsPlanarEndCut(body, cap, corner, from, to, rib, tolerance) ||
                !TryClipRoundUnderBoxCornerEdge(body, endSite.First, vertex, from, radius, roundoff, token, out var heldFloor) ||
                !TryClipRoundUnderBoxCornerEdge(body, endSite.Second, vertex, to, radius, roundoff, token, out var heldWall) ||
                !TryProjectStraightCliffTrim(rib, cap.Chart, roundoff, out var trim) ||
                !WithinRoundUnderBoxCornerLift(body.GetFace(cap.Id), rib, trim, new(rib.DomainStart, rib.DomainEnd), tolerance / 2, token))
                return false;
            preparedEnd = new(vertex, cap.Id, rib, heldFloor, heldWall, trim);
            return true;
        }

        bool PrepareArm(BrepEdgeId guide, BrepFaceId sideId, BSplineSurface form, IBrepFaceLabel label,
            PlanarTaperFace? planar, ICurve3d? sideTrim, [NotNullWhen(true)] out RoundUnderBoxCornerArm? arm)
        {
            arm = null;
            var bottomRail = form.CreateIsoCurveAtV(0);
            var upperRail = form.CreateIsoCurveAtV(1);
            if (!TryProjectStraightCliffTrim(bottomRail, floor.Chart, roundoff, out var floorTrim) ||
                planar is not null && !TryProjectStraightCliffTrim(upperRail, planar.Chart, roundoff, out sideTrim) ||
                sideTrim is null || !WithinRoundUnderBoxCornerLift(body.GetFace(floorId), bottomRail, floorTrim,
                    new(bottomRail.DomainStart, bottomRail.DomainEnd), tolerance / 2, token) ||
                !WithinRoundUnderBoxCornerLift(body.GetFace(sideId), upperRail, sideTrim,
                    new(upperRail.DomainStart, upperRail.DomainEnd), tolerance / 2, token))
                return false;
            arm = new(guide, sideId, form, label, floorTrim, sideTrim);
            return true;
        }

        bool ClearsUpperSupports()
        {
            var origin = new RoundedVector3d(bottom);
            var inward = new RoundedVector3d(floor.Inward);
            for (var i = 0; i < body.Faces.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                if (heldFaces.Contains(id))
                    continue;
                var surface = body.GetFace(id).Surface;
                foreach (var weight in surface.Weights)
                    if (!(weight > 0))
                        return false;
                foreach (var point in surface.ControlPoints)
                    if (!((new RoundedVector3d(point) - origin).Dot(inward).Low > radius + tolerance))
                        return false;
            }
            return true;
        }
    }

    private static bool TryClipRoundUnderBoxCornerEdge(Brep body, BrepEdgeId id, BrepVertexId old, Point3d contact,
        double radius, double reach, CancellationToken token, out RoundUnderBoxCornerClip clip)
    {
        clip = default!;
        var edge = body.GetEdge(id);
        var fromStart = edge.StartVertex == old;
        if (edge.Curve is not LineSegment3d line || (!fromStart && edge.EndVertex != old) ||
            !HasCertifiedTwoOwnerTrims(body, id, reach * 16, requireSameClock: true, token) ||
            !CurveGapQueries.TryBoundPointDistance(contact, body.GetVertex(old).Point, out var distance) || Math.Abs(distance - radius) > reach ||
            line.SolvePoint(contact, new(CurvePointQuery.Intersect, reach), edge.Interval) is not [var hit] ||
            hit.Parameters.Length != 0 || !(edge.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < edge.Interval.Max))
            return false;
        var t = hit.Parameters.Min;
        if (!CurveGapQueries.TryBoundPointDistance(line.Evaluate(t), contact, out var gap) || gap > reach)
            return false;
        clip = new(id, old, fromStart ? new(t, edge.Interval.Max) : new(edge.Interval.Min, t), line.Evaluate(t));
        return true;
    }

    private static bool TryReadRoundUnderBoxCornerWallTrim(Brep body, BrepFaceId wall, BrepEdgeId oldRail, BrepVertexId left,
        RoundUnderBoxCornerClip first, RoundUnderBoxCornerClip last, double reach, [NotNullWhen(true)] out ICurve3d? result)
    {
        result = null;
        var edge = body.GetEdge(oldRail);
        if (Read(oldRail) is not LineSegment3d old || Read(first.Edge) is not LineSegment3d firstTrim ||
            Read(last.Edge) is not LineSegment3d lastTrim)
            return false;
        var clock = edge.Interval;
        var leftClock = edge.StartVertex == left ? clock.Min : clock.Max;
        var rightClock = edge.StartVertex == left ? clock.Max : clock.Min;
        var a = old.Evaluate(leftClock);
        var b = old.Evaluate(rightClock);
        var newA = firstTrim.Evaluate(ClippedStation(first));
        var newB = lastTrim.Evaluate(ClippedStation(last));
        if (a.Y != b.Y || !(Math.Abs(newA.X - a.X) <= reach && Math.Abs(newB.X - b.X) <= reach && Math.Abs(newA.Y - newB.Y) <= reach))
            return false;
        result = new LineSegment3d(new(a.X, newA.Y, 0), new(b.X, newA.Y, 0)).ToBSplineCurve().Reparameterize(clock);
        return true;

        ICurve3d? Read(BrepEdgeId id)
        {
            foreach (var use in body.GetRadialEdgeUses(id))
                if (use.Face == wall)
                    return body.GetLoop(body.GetFace(wall).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            return null;
        }

        double ClippedStation(RoundUnderBoxCornerClip cut) => body.GetEdge(cut.Edge).StartVertex == cut.OriginalVertex
            ? cut.Retained.Min : cut.Retained.Max;
    }

    private static bool WithinRoundUnderBoxCornerLift(BrepFace owner, ICurve3d rail, ICurve3d trim, ParameterInterval clock,
        double within, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
        return Brep.TryBoundRoundUnderBoxCornerPlanarLift(owner, rail, trim, clock, within, out _) ||
            CurveGapQueries.TryBoundLiftGapInDomain(rail, trim, owner.Surface, domain, clock, within, token, out var bound,
                allowPolynomialTaylor: true, usePolynomialPieces: true) && bound <= within;
    }
}

public sealed partial class Brep
{
    internal static bool TryBoundRoundUnderBoxCornerPlanarLift(BrepFace owner, ICurve3d rail, ICurve3d trim,
        ParameterInterval clock, double within, out double bound)
    {
        bound = 0;
        var form = owner.Surface;
        if (form is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } ||
            (owner.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(form, relativeTolerance: 0)) is not { } plane)
            return false;
        var debit = BoundEdgeTrimPlaneForm(plane, form);
        var room = ((RoundedInterval)within).TightSubtract(debit).Low;
        if (!(room > 0) || !TryBoundSharedWeightPlanarTrim(rail, trim, plane,
                owner.ModeledDomain ?? form.ActiveSurfaceBounds, clock, room, out var lifted))
            return false;
        bound = ((RoundedInterval)lifted).TightAdd(debit).High;
        return bound <= within;
    }
}
