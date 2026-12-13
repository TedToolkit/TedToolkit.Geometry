// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the single meeting of opposed rails in blend/fillet_executive/session/touching_rails.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PocketRailContact(BrepEdgeId Line, double LineClock, Point3d Point, double Roundoff);

    internal bool TryRoundTouchingPocketRails(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] added)
    {
        rounded = null;
        added = [];
        token.ThrowIfCancellationRequested();
        if (rounds.Length != 5 || !(_faces.Length == 13 && _edges.Length == 27 && _vertices.Length == 18 && _loops.Length == 15) ||
            !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;

        var radius = rounds[0].Radius;
        if (!(radius > Math.Max(tolerance, 1e-12) && double.IsFinite(radius)))
            return false;
        var guide = default(BrepEdgeId?);
        Span<BrepEdgeRound> walls = stackalloc BrepEdgeRound[4];
        var next = 0;
        foreach (var request in rounds)
        {
            if ((uint)request.Edge.Index >= (uint)_edges.Length || request.Radius != radius ||
                GetEdge(request.Edge) is not { StartVertex: { } from, EndVertex: { } to })
                return false;
            if (from == to)
            {
                if (guide.HasValue)
                    return false;
                guide = request.Edge;
            }
            else if (next < walls.Length)
                walls[next++] = request;
            else
                return false;
        }

        try
        {
            if (guide is not { } boss || next != walls.Length ||
                !TryReadOriginalPocketBossRail(boss, out var floor, out var cylinder, out var support, out var hole, out var meridian) ||
                !TryRoundRectangularPocketFloor(walls, tolerance, token, out var wallRound, out var wallFaces) ||
                !TryReadPocketRailContact(wallRound, floor, support, radius, tolerance, token, out var contact))
                return false;

            Brep result;
            BrepFaceId roundFace;
            if (contact is { } touch)
            {
                // The ordinary ring fit has clearance on the original floor, before the separate
                // wall round consumes its side. Each result therefore supplies independently certified rails.
                token.ThrowIfCancellationRequested();
                if (!ExactRoundBuilder.TryInsertCircularRound(this, boss, radius, out var toroidal, out var made, tolerance) ||
                    !TryJoinTouchingPocketRails(wallRound, toroidal, made, floor, cylinder, hole, boss, meridian, touch,
                        tolerance, token, out var joined))
                    return false;
                result = joined;
                roundFace = new(wallRound._faces.Length);
            }
            else
            {
                token.ThrowIfCancellationRequested();
                if (!ExactRoundBuilder.TryInsertCircularRound(wallRound, boss, radius, out var disjoint, out roundFace, tolerance))
                    return false;
                result = disjoint;
            }

            if (!result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !result.CheckOutwardSolid(cancellationToken: token).IsOutward || result.GetMaterialCensus() != (1, 0))
                return false;
            added = [.. wallFaces, roundFace];
            rounded = result;
            return true;
        }
        catch (Exception exception) when (exception is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadOriginalPocketBossRail(BrepEdgeId guide, out BrepFaceId floor, out BrepFaceId cylinder,
        [NotNullWhen(true)] out CylinderFaceLabel? support, out BrepLoopId hole, out BrepEdgeId meridian)
    {
        floor = cylinder = default;
        hole = default;
        meridian = default;
        support = null;
        if (GetRadialEdgeUses(guide) is not [var first, var second] || first.Face == second.Face)
            return false;
        cylinder = GetFace(first.Face).SurfaceLabel is CylinderFaceLabel ? first.Face : second.Face;
        floor = cylinder == first.Face ? second.Face : first.Face;
        var wall = GetFace(cylinder);
        if (wall.SurfaceLabel is not CylinderFaceLabel label || wall.Loops is not [var wallLoop] ||
            label.Frame.XAxis != new Vector3d(1, 0, 0) || label.Frame.YAxis != new Vector3d(0, 1, 0) ||
            label.Frame.ZAxis != new Vector3d(0, 0, 1) ||
            GetFace(floor) is not { Plane: not null, Loops: [_, var opening] } ||
            GetLoop(opening).Edges is not [var original] || original.Edge != guide)
            return false;
        var seams = GetLoop(wallLoop).Edges.ToArray().GroupBy(use => use.Edge).Where(group => group.Count() == 2).ToArray();
        if (seams is not [var seam] || GetEdge(seam.Key).Curve is not LineSegment3d)
            return false;
        support = label;
        hole = opening;
        meridian = seam.Key;
        return true;
    }

    private static bool TryReadPocketRailContact(Brep walls, BrepFaceId floor, CylinderFaceLabel boss, double radius,
        double tolerance, CancellationToken token, out PocketRailContact? contact)
    {
        contact = null;
        var owner = walls.GetFace(floor);
        if (owner is not { Plane: { } plane, Loops: [var outside, _] } || walls.GetLoop(outside).Edges is not [_, _, _, _])
            return false;
        var center = boss.Frame.Origin;
        var radial = ((RoundedInterval)boss.Radius).TightAdd(radius);
        var exactRadius = boss.Radius + radius;
        var roundoff = Math.BitIncrement(CertifiedGeometry.Gamma(1024) * Math.Max(1, walls._vertices.Max(v => v.Point.MaximumMagnitude)));
        if (!(roundoff > 0 && roundoff < tolerance / 16))
            return false;
        foreach (var use in walls.GetLoop(outside).Edges)
        {
            token.ThrowIfCancellationRequested();
            var edge = walls.GetEdge(use.Edge);
            if (edge.Curve is not LineSegment3d line || line.Start.Z != plane.Origin.Z || line.End.Z != plane.Origin.Z ||
                (line.Start.X == line.End.X) == (line.Start.Y == line.End.Y) ||
                walls.GetRadialEdgeUses(use.Edge) is not [var a, var b])
                return false;

            var alongX = line.Start.X == line.End.X;
            var from = alongX ? center.X : center.Y;
            var level = alongX ? line.Start.X : line.Start.Y;
            var sign = Math.Sign(level - from);
            var gap = ((RoundedInterval)(sign * level)).TightSubtract(sign * from).TightSubtract(radial);
            var mate = a.Face == floor ? b.Face : a.Face;
            if (sign == 0 || walls.GetFace(mate).SurfaceLabel is not CylinderFaceLabel wall || wall.Radius != radius)
                return false;
            foreach (var point in walls.GetFace(mate).Surface.ControlPoints)
                if (sign * (alongX ? point.X : point.Y) < sign * level - roundoff)
                    return false;

            if (gap.Low > roundoff)
                continue;
            // The outward sum encloses a nonzero addition even when its exact value is representable.
            // Prove both equalities independently before admitting a zero-gap meeting.
            if (contact.HasValue || !ExactVectorAlignment.HasExactOffset(boss.Radius, exactRadius, radius) ||
                !ExactVectorAlignment.HasExactOffset(sign * from, sign * level, exactRadius))
                return false;

            var pointOnBoth = new Point3d(alongX ? level : center.X, alongX ? center.Y : level, plane.Origin.Z);
            var foot = line.ClosestPointTo(pointOnBoth);
            if (!(edge.Interval.Min < foot.Parameter && foot.Parameter < edge.Interval.Max) ||
                !CurveGapQueries.TryBoundPointDistance(line.Evaluate(foot.Parameter), pointOnBoth, out var miss) || miss > roundoff)
                return false;
            contact = new(use.Edge, foot.Parameter, pointOnBoth, roundoff);
        }
        return true;
    }

    private bool TryJoinTouchingPocketRails(Brep walls, Brep ring, BrepFaceId torus, BrepFaceId floor, BrepFaceId cylinder,
        BrepLoopId hole, BrepEdgeId sourceRail, BrepEdgeId meridian, PocketRailContact touch, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var floorFace = walls.GetFace(floor);
        if (!ReferenceEquals(GetFace(floor).NurbsForm, ring.GetFace(floor).NurbsForm) ||
            !ReferenceEquals(GetLoop(hole), walls.GetLoop(hole)) ||
            !ReferenceEquals(GetEdge(sourceRail).Curve, walls.GetEdge(sourceRail).Curve) ||
            ring.GetLoop(hole).Edges is not [var floorRail] || ring.GetFace(torus).Loops is not [var roundedRing] ||
            !HasPocketContactTorusHull(walls, ring.GetFace(torus), floor, touch.Roundoff) ||
            ring.GetFace(cylinder).ModeledDomain is null ||
            !ReferenceEquals(GetEdge(meridian).Curve, ring.GetEdge(meridian).Curve) ||
            !(ring.GetEdge(meridian).Interval.Length < GetEdge(meridian).Interval.Length) ||
            (ring._faces.Length, ring._edges.Length, ring._loops.Length, ring._vertices.Length) !=
                (_faces.Length + 1, _edges.Length + 2, _loops.Length + 1, _vertices.Length + 1) ||
            ring.GetFace(cylinder).Loops is not [var wallLoop] ||
            !walls.HasPocketPairedLift(touch.Line, tolerance, token) || !ring.HasPocketPairedLift(floorRail.Edge, tolerance, token) ||
            !TryReadTouchingRingClock(ring, floorRail.Edge, floorFace.Plane!.Origin.Z, touch, out var clock, out var oldSeam))
            return false;

        var vertices = walls._vertices.ToList();
        var sourceAnchor = GetEdge(sourceRail).StartVertex!.Value;
        vertices[sourceAnchor.Index] = ring.GetVertex(sourceAnchor);
        var newRailVertex = new BrepVertexId(vertices.Count);
        vertices.Add(ring._vertices[^1]);
        var shared = oldSeam is { } seam ? MapVertex(seam) : new BrepVertexId(vertices.Count);
        if (!oldSeam.HasValue)
            vertices.Add(new(touch.Point));

        var edges = walls._edges.ToList();
        edges[sourceRail.Index] = MapEdge(ring.GetEdge(sourceRail));
        edges[meridian.Index] = MapEdge(ring.GetEdge(meridian));
        for (var i = _edges.Length; i < ring._edges.Length; i++)
            edges.Add(MapEdge(ring._edges[i]));
        var loops = walls._loops.ToList();
        loops[hole.Index] = MapLoop(ring.GetLoop(hole));
        loops[wallLoop.Index] = MapLoop(ring.GetLoop(wallLoop));
        var torusLoop = new BrepLoopId(loops.Count);
        loops.Add(MapLoop(ring.GetLoop(roundedRing)));
        var faces = walls._faces.ToList();
        faces[cylinder.Index] = ring.GetFace(cylinder);
        var roundId = new BrepFaceId(faces.Count);
        faces.Add(ring.GetFace(torus).WithLoops([torusLoop]));

        var shells = new BrepShell[walls._shells.Length];
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = walls._shells[i];
            if (ring._shells[i].Region != shell.Region ||
                ring._shells[i].Faces.ToArray().Where(use => use.Face == torus).ToArray() is not [var side])
                return false;
            shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(roundId, side.IsReversed)], shell.WireEdges.ToArray(), shell.Vertex);
        }

        var radial = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < walls._edges.Length; i++)
            if (i != sourceRail.Index && i != meridian.Index)
                radial[i] = walls.GetAuthoredRadialUses(i);
        var staged = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, _regions, radial, tolerance: Tolerance);
        var circle = MapId(floorRail.Edge);
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>> { [touch.Line] = [(touch.LineClock, shared)] };
        if (!oldSeam.HasValue)
            cuts.Add(circle, [(clock, shared)]);
        var (split, pieces) = staged.ApplyBoundarySplits(vertices.ToArray(), cuts, token, preserveMatchedTrimParameters: true);
        foreach (var (parent, children) in pieces)
            if (children.Length != 2 || children.Any(child => !KeepsPocketSplitClock(staged, parent, split, child)))
                return false;

        return TrySplicePocketContact(split, floor, floorFace.Loops[0], hole, roundId, torusLoop, shared,
            touch.Roundoff, token, out result);

        BrepVertexId MapVertex(BrepVertexId id) => id.Index == _vertices.Length ? newRailVertex : id;
        BrepEdgeId MapId(BrepEdgeId id) => id.Index < _edges.Length ? id : new(walls._edges.Length + id.Index - _edges.Length);
        BrepEdge MapEdge(BrepEdge edge) => edge with
        {
            StartVertex = edge.StartVertex is { } start ? MapVertex(start) : null,
            EndVertex = edge.EndVertex is { } end ? MapVertex(end) : null,
        };
        BrepLoop MapLoop(BrepLoop loop) => new(Enumerable.Range(0, loop.TrimCount).Select(index =>
        {
            var trim = loop.GetTrim(index);
            return trim with { Edge = trim.Edge is { } id ? MapId(id) : null };
        }).ToArray(), loop.Vertex);
    }

    private static bool HasPocketContactTorusHull(Brep walls, BrepFace toroidal, BrepFaceId floor, double roundoff)
    {
        if (toroidal.SurfaceLabel is not TorusFaceLabel torus || Math.Abs(torus.Frame.ZAxis.Z) != 1 ||
            !toroidal.Surface.LiesOnAnalyticSupport(new TorusSurface3d(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians)))
            return false;
        var center = torus.Frame.Origin;
        var owner = walls.GetFace(floor);
        var low = owner.Plane!.Origin.Z;
        foreach (var boundary in walls.GetLoop(owner.Loops[0]).Edges)
        {
            var line = (LineSegment3d)walls.GetEdge(boundary.Edge).Curve;
            var alongX = line.Start.X == line.End.X;
            var level = alongX ? line.Start.X : line.Start.Y;
            var sign = Math.Sign(level - (alongX ? center.X : center.Y));
            if (sign == 0)
                return false;
            foreach (var point in toroidal.Surface.ControlPoints)
                if (point.Z < low - roundoff || point.Z > low + torus.MinorRadius + roundoff ||
                    sign * (alongX ? point.X : point.Y) > sign * level + roundoff)
                    return false;
        }
        return true;
    }

    private static bool TryReadTouchingRingClock(Brep ring, BrepEdgeId rail, double floor, PocketRailContact touch,
        out double clock, out BrepVertexId? seam)
    {
        clock = double.NaN;
        seam = null;
        var edge = ring.GetEdge(rail);
        if (edge is not { Curve: BSplineCurve profile, StartVertex: { } anchor, EndVertex: { } last } || anchor != last ||
            profile is not { Degree: 2, IsClamped: true, ControlPoints.Length: 9 } ||
            profile.Knots is not [_, _, _, var first, var firstCopy, var middle, var middleCopy, var end, var endCopy, _, _, _] ||
            first != firstCopy || middle != middleCopy || end != endCopy || !edge.Interval.HasSameBounds(profile.DomainStart, profile.DomainEnd))
            return false;
        foreach (var point in profile.ControlPoints)
            if (Math.Abs(point.Z - floor) > touch.Roundoff)
                return false;
        var atStart = Reaches(edge.Interval.Min, SplineKnotSide.Right);
        var atEnd = Reaches(edge.Interval.Max, SplineKnotSide.Left);
        if (atStart != atEnd)
            return false;
        foreach (var station in new[] { first, middle, end })
        {
            if (!Reaches(station, SplineKnotSide.Right))
                continue;
            if (atStart || double.IsFinite(clock))
                return false;
            clock = station;
        }
        if (!atStart)
            return double.IsFinite(clock);
        if (!CurveGapQueries.TryBoundPointDistance(ring.GetVertex(anchor).Point, touch.Point, out var gap) || gap > touch.Roundoff)
            return false;
        clock = edge.Interval.Min;
        seam = anchor;
        return true;

        bool Reaches(double parameter, SplineKnotSide side) => CurveGapQueries.TryBoundPointDistance(
            profile.Evaluate(parameter, side), touch.Point, out var gap) && gap <= touch.Roundoff;
    }

    private static bool KeepsPocketSplitClock(Brep source, BrepEdgeId parent, Brep split, BrepEdgeId child)
    {
        var prior = source.GetEdge(parent);
        var held = split.GetEdge(child);
        if (!ReferenceEquals(prior.Curve, held.Curve) || !held.Interval.IsContainedBy(prior.Interval) ||
            split.GetRadialEdgeUses(child) is not [var a, var b])
            return false;
        return Keeps(a) && Keeps(b);

        bool Keeps(BrepEdgeUseReference use)
        {
            foreach (var original in source.GetRadialEdgeUses(parent))
            {
                if ((use.Face, use.LoopIndex, use.IsUpper) != (original.Face, original.LoopIndex, original.IsUpper))
                    continue;
                var owner = source.GetFace(use.Face);
                var loop = owner.Loops[use.LoopIndex];
                var old = source.GetLoop(loop).GetTrim(original.TrimIndex);
                var now = split.GetLoop(loop).GetTrim(use.TrimIndex);
                var basis = old.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : old.ParameterCurve;
                return now.ParameterCurve is BoundedUvCurve restricted && ReferenceEquals(basis, restricted.Source) &&
                    now.IsReversed == old.IsReversed && held.Interval.HasSameBounds(restricted.DomainStart, restricted.DomainEnd);
            }
            return false;
        }
    }

    private static bool TrySplicePocketContact(Brep body, BrepFaceId floor, BrepLoopId outside, BrepLoopId hole, BrepFaceId torus,
        BrepLoopId torusLoop, BrepVertexId contact, double roundoff, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        if (torusLoop.Index != body._loops.Length - 1 || !TryRotate(outside, out var first) || !TryRotate(hole, out var second))
            return false;
        var joined = first.Concat(second).ToArray();
        var loops = body._loops[..^1];
        loops[outside.Index] = new(joined);
        // The old hole retires and its slot carries the torus loop, leaving the authored indices of all other faces intact.
        loops[hole.Index] = body.GetLoop(torusLoop);
        var faces = (BrepFace[])body._faces.Clone();
        faces[floor.Index] = body.GetFace(floor).WithLoops([outside]);
        faces[torus.Index] = body.GetFace(torus).WithLoops([hole]);

        var floorSlots = new Dictionary<BrepEdgeId, int>();
        for (var i = 0; i < joined.Length; i++)
            if (joined[i].Edge is not { } edge || !floorSlots.TryAdd(edge, i))
                return false;
        var radial = new BrepEdgeUseReference[]?[body._edges.Length];
        for (var i = 0; i < radial.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (body.GetAuthoredRadialUses(i) is { } uses)
                radial[i] = floorSlots.TryGetValue(new(i), out var slot) ? Array.ConvertAll(uses, use => use.Face == floor
                    ? use with { LoopIndex = 0, TrimIndex = slot } : use) : uses;
        }
        var stage = new Brep(body._vertices, body._edges, loops, faces, body._shells, body._regions, radial, tolerance: body.Tolerance);
        if (!ExactRoundBuilder.TryCoverTaperedWedgeRoundoff(stage, [contact], roundoff, out var covered))
            return false;
        covered[contact.Index] = covered[contact.Index] with { Tolerance = Math.Max(covered[contact.Index].Tolerance, body.GetVertex(contact).Tolerance) };
        result = new Brep(covered, stage._edges, loops, faces, stage._shells, stage._regions, radial, tolerance: stage.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        return true;

        bool TryRotate(BrepLoopId id, out BrepTrim[] directed)
        {
            directed = [];
            var source = body.GetLoop(id);
            var index = -1;
            for (var i = 0; i < source.TrimCount; i++)
            {
                var trim = source.GetTrim(i);
                if (trim.Edge is not { } edge)
                    return false;
                var spatial = body.GetEdge(edge);
                if ((trim.IsReversed ? spatial.EndVertex : spatial.StartVertex) != contact)
                    continue;
                if (index >= 0)
                    return false;
                index = i;
            }
            if (index < 0)
                return false;
            directed = new BrepTrim[source.TrimCount];
            for (var i = 0; i < directed.Length; i++)
                directed[i] = source.GetTrim((index + i) % directed.Length);
            return true;
        }
    }
}
