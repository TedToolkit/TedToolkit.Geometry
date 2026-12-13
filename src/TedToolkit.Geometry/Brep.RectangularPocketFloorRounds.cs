// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the four mitred wall rounds used by the pocket in SolidCore #23835.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record RectangularPocketSide(BrepEdgeId Guide, BrepFaceId Wall, BrepLoopId Loop,
        BrepEdgeId Lip, PlanarSurface3d Plane);

    private sealed record RectangularPocketFloor(BrepFaceId Face, BrepLoopId Loop, PlanarSurface3d Plane,
        RectangularPocketSide[] Sides, Dictionary<BrepVertexId, BrepEdgeId> Uprights,
        Point3d Minimum, Point3d Maximum, double Roundoff);

    internal bool TryRoundRectangularPocketFloor(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] added)
    {
        rounded = null;
        added = [];
        token.ThrowIfCancellationRequested();
        if (rounds.Length != 4 || !double.IsFinite(tolerance) || tolerance <= 0 || !IsManifoldSolid ||
            GetMaterialCensus() != (1, 0) || _shells.Length != 2)
            return false;
        var radius = rounds[0].Radius;
        if (!(radius > Math.Max(tolerance, 1e-12) && double.IsFinite(radius)))
            return false;
        var picks = new HashSet<BrepEdgeId>();
        foreach (var request in rounds)
            if (request.Radius != radius || (uint)request.Edge.Index >= (uint)_edges.Length || !picks.Add(request.Edge))
                return false;

        try
        {
            if (!TryReadRectangularPocketFloor(picks, radius, tolerance, token, out var pocket) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            var size = pocket.Maximum.OffsetFrom(pocket.Minimum);
            var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(pocket.Minimum.OffsetFrom(default)), size.X, size.Y, size.Z);
            var guides = new BrepEdgeId[4];
            var count = 0;
            for (var i = 0; i < cutter._edges.Length; i++)
            {
                var edge = cutter._edges[i];
                if (cutter.GetVertex(edge.StartVertex!.Value).Point.Z != pocket.Minimum.Z ||
                    cutter.GetVertex(edge.EndVertex!.Value).Point.Z != pocket.Minimum.Z)
                    continue;
                if (count == guides.Length)
                    return false;
                guides[count++] = new(i);
            }
            // The convex cutter supplies only the four regular cylindrical bands and their mitres.
            // The retained pocket faces and every unaffected boundary stay in the original snapshot.
            if (count != guides.Length || !ExactRoundBuilder.TryRoundEdges(cutter, guides, radius, out var donor, tolerance) ||
                !TryAssembleRectangularPocketFloor(pocket, donor, radius, tolerance, token, out var result))
                return false;

            added = Enumerable.Range(_faces.Length, 4).Select(index => new BrepFaceId(index)).ToArray();
            rounded = result;
            return true;
        }
        catch (Exception exception) when (exception is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadRectangularPocketFloor(HashSet<BrepEdgeId> picks, double radius, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out RectangularPocketFloor? pocket)
    {
        pocket = null;
        var scale = Math.Max(1, _vertices.Max(v => v.Point.MaximumMagnitude));
        var roundoff = Math.BitIncrement(CertifiedGeometry.Gamma(1024) * scale);
        if (!(roundoff > 0 && roundoff < tolerance / 16) || GetRadialEdgeUses(picks.First()) is not [var a, var b])
            return false;
        var face = ContainsFloorSelection(a.Face) ? a.Face : b.Face;
        var floor = GetFace(face);
        if (!ContainsFloorSelection(face) || floor.Plane is not { } plane || PocketOutwardNormal(face, plane) != new Vector3d(0, 0, 1))
            return false;

        var outer = GetLoop(floor.Loops[0]);
        var guides = outer.Edges.ToArray();
        var corners = new HashSet<BrepVertexId>();
        foreach (var id in picks)
        {
            token.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge is not { Curve: LineSegment3d segment, StartVertex: { } from, EndVertex: { } to,
                    CurveLabel: null, MassAttribute: null, IsNativeBareLine: null } ||
                edge.Interval != new ParameterInterval(0, 1) || segment.Start != GetVertex(from).Point || segment.End != GetVertex(to).Point ||
                segment.Start.Z != plane.Origin.Z || segment.End.Z != plane.Origin.Z ||
                (segment.Start.X == segment.End.X) == (segment.Start.Y == segment.End.Y) ||
                !HasPocketPairedLift(id, tolerance, token))
                return false;
            corners.Add(from);
            corners.Add(to);
        }
        if (corners.Count != 4 || corners.Any(id => GetVertex(id).MassAttribute.HasValue))
            return false;
        var points = corners.Select(id => GetVertex(id).Point).ToArray();
        var x0 = points.Min(p => p.X);
        var x1 = points.Max(p => p.X);
        var y0 = points.Min(p => p.Y);
        var y1 = points.Max(p => p.Y);
        var floorZ = plane.Origin.Z;
        if (!(x1 - x0 - 2 * radius > 8 * roundoff && y1 - y0 - 2 * radius > 8 * roundoff) ||
            points.Any(p => (p.X != x0 && p.X != x1) || (p.Y != y0 && p.Y != y1)))
            return false;

        var sides = new RectangularPocketSide[4];
        var walls = new HashSet<BrepFaceId>();
        var uprights = new Dictionary<BrepVertexId, BrepEdgeId>();
        var roof = default(BrepFaceId?);
        var roofZ = double.NaN;
        for (var i = 0; i < sides.Length; i++)
        {
            var guide = guides[i].Edge;
            var edge = GetEdge(guide);
            var p = GetVertex(edge.StartVertex!.Value).Point;
            var q = GetVertex(edge.EndVertex!.Value).Point;
            if (GetRadialEdgeUses(guide) is not [var first, var second])
                return false;
            var wall = first.Face == face ? second.Face : first.Face;
            var expected = p.X == q.X ? new Vector3d(p.X == x0 ? 1 : -1, 0, 0) : new Vector3d(0, p.Y == y0 ? 1 : -1, 0);
            if (wall == face || !walls.Add(wall) || GetFace(wall) is not { Plane: { } support, Loops: [var loop] } ||
                PocketOutwardNormal(wall, support) != expected ||
                (p.X == q.X ? support.Origin.X != p.X : support.Origin.Y != p.Y) ||
                GetLoop(loop).TrimCount != 4 || GetLoop(loop).Edges is not [_, _, _, _])
                return false;
            BrepEdgeId? lip = null;
            foreach (var use in GetLoop(loop).Edges)
            {
                var id = use.Edge;
                if (id == guide)
                    continue;
                if (GetEdge(id) is not { Curve: LineSegment3d line, StartVertex: { } from, EndVertex: { } to } held ||
                    GetRadialEdgeUses(id) is not [var low, var high] || !HasPocketPairedLift(id, tolerance, token))
                    return false;
                var start = GetVertex(from).Point;
                var stop = GetVertex(to).Point;
                var other = low.Face == wall ? high.Face : low.Face;
                if (start.Z == stop.Z && start.Z > floorZ)
                {
                    if (lip.HasValue || roof.HasValue && (roof != other || roofZ != start.Z) ||
                        GetFace(other).Plane is not { } roofPlane || roofPlane.Origin.Z != start.Z ||
                        PocketOutwardNormal(other, roofPlane) != new Vector3d(0, 0, 1))
                        return false;
                    roof = other;
                    roofZ = start.Z;
                    lip = id;
                }
                else
                {
                    var lower = start.Z < stop.Z ? from : to;
                    if (!corners.Contains(lower) || start.X != stop.X || start.Y != stop.Y ||
                        (GetVertex(lower).Point != p && GetVertex(lower).Point != q) ||
                        line.Evaluate(held.Interval.Min) != start || line.Evaluate(held.Interval.Max) != stop ||
                        uprights.TryGetValue(lower, out var found) && found != id)
                        return false;
                    uprights[lower] = id;
                }
            }
            if (lip is not { } upper)
                return false;
            sides[i] = new(guide, wall, loop, upper, support);
        }
        if (uprights.Count != 4 || !(roofZ - floorZ - radius > 8 * roundoff))
            return false;
        foreach (var (vertex, id) in uprights)
        {
            var edge = GetEdge(id);
            var upper = edge.StartVertex == vertex ? edge.EndVertex!.Value : edge.StartVertex!.Value;
            if (GetVertex(upper).Point.Z != roofZ || GetRadialEdgeUses(id) is not [var first, var second] ||
                !walls.Contains(first.Face) || !walls.Contains(second.Face) || first.Face == second.Face)
                return false;
        }

        var inset = new Bounds2d(new ParameterInterval(x0 + radius, x1 - radius), new ParameterInterval(y0 + radius, y1 - radius));
        var heldBoss = new HashSet<BrepFaceId>();
        if (floor.Loops.Length == 2 && !TryReadHeldPocketBoss(face, floor.Loops[1], inset, roundoff, tolerance, token, heldBoss))
            return false;
        for (var i = 0; i < _faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (id == face || walls.Contains(id) || heldBoss.Contains(id))
                continue;
            var foreign = GetFace(id);
            if (foreign.Plane is null)
                return false;
            var hull = foreign.Surface.GetControlNetBounds();
            if (!(hull.Max.Z < floorZ - roundoff || hull.Min.Z > floorZ + radius + roundoff || hull.Max.X < x0 - roundoff ||
                hull.Min.X > x1 + roundoff || hull.Max.Y < y0 - roundoff || hull.Min.Y > y1 + roundoff))
                return false;
        }

        pocket = new(face, floor.Loops[0], plane, sides, uprights, new(x0, y0, floorZ), new(x1, y1, roofZ), roundoff);
        return true;

        bool ContainsFloorSelection(BrepFaceId candidate)
        {
            var loops = GetFace(candidate).Loops;
            return loops.Length is 1 or 2 && GetLoop(loops[0]).TrimCount == 4 &&
                picks.SetEquals(GetLoop(loops[0]).Edges.ToArray().Select(use => use.Edge));
        }
    }

    private bool TryReadHeldPocketBoss(BrepFaceId floor, BrepLoopId hole, Bounds2d inset, double roundoff, double tolerance,
        CancellationToken token, HashSet<BrepFaceId> held)
    {
        if (GetLoop(hole).TrimCount != 1 || GetLoop(hole).Edges is not [var baseUse] ||
            GetRadialEdgeUses(baseUse.Edge) is not [var a, var b] ||
            GetEdge(baseUse.Edge) is not { Curve: BSplineCurve rim, StartVertex: { } anchor, EndVertex: { } other } || anchor != other ||
            !HasPocketPairedLift(baseUse.Edge, tolerance, token) || !Fits(rim.ControlPoints))
            return false;
        var cylinder = a.Face == floor ? b.Face : a.Face;
        var wall = GetFace(cylinder);
        if (wall.SurfaceLabel is not CylinderFaceLabel label || wall.Loops is not [var loop] ||
            label.Frame.ZAxis != new Vector3d(0, 0, 1) || !Fits(wall.Surface.ControlPoints) ||
            !wall.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
            return false;
        var walls = GetLoop(loop).Edges.ToArray();
        var caps = walls.Select(use => use.Edge).GroupBy(id => id).Where(group => group.Count() == 1 && group.Key != baseUse.Edge)
            .Select(group => group.Key).ToArray();
        if (GetLoop(loop).TrimCount != 4 || walls.Length != 4 || caps is not [var tip] || GetRadialEdgeUses(tip) is not [var c, var d])
            return false;
        var cap = c.Face == cylinder ? d.Face : c.Face;
        var disk = GetFace(cap);
        if (disk.Loops is not [var boundary] || GetLoop(boundary).TrimCount != 1 ||
            GetLoop(boundary).Edges is not [var rimUse] || rimUse.Edge != tip ||
            !AffineSurfaceChart.TryCreate(disk.Surface, out var chart) || chart.Frame.ZAxis.X != 0 || chart.Frame.ZAxis.Y != 0 ||
            !Fits(disk.Surface.ControlPoints))
            return false;
        held.Add(cylinder);
        held.Add(cap);
        return true;

        bool Fits(ReadOnlySpan<Point3d> points)
        {
            foreach (var point in points)
                if (!(inset.U.Min + roundoff < point.X && point.X < inset.U.Max - roundoff &&
                    inset.V.Min + roundoff < point.Y && point.Y < inset.V.Max - roundoff))
                    return false;
            return !points.IsEmpty;
        }
    }

    private Vector3d PocketOutwardNormal(BrepFaceId id, PlanarSurface3d plane) =>
        plane.Normal.Scale(ReadOutwardFaceUse(id).IsReversed ? -1 : 1);

    private bool TryAssembleRectangularPocketFloor(RectangularPocketFloor pocket, Brep donor, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var vertices = new BrepVertex[_vertices.Length + 4];
        var edges = new BrepEdge[_edges.Length + 8];
        var faces = new BrepFace[_faces.Length + 4];
        var loops = new BrepLoop[_loops.Length + 4];
        _vertices.CopyTo(vertices, 0);
        _edges.CopyTo(edges, 0);
        _loops.CopyTo(loops, 0);
        _faces.CopyTo(faces, 0);

        var floorVertex = new Dictionary<BrepVertexId, BrepVertexId>();
        var cornerByPoint = new Dictionary<Point3d, BrepVertexId>();
        var mitreEdges = new Dictionary<(BrepVertexId, BrepVertexId), BrepEdgeId>();
        var changed = new HashSet<BrepEdgeId>();
        foreach (var (corner, upright) in pocket.Uprights.OrderBy(item => item.Key.Index))
        {
            token.ThrowIfCancellationRequested();
            var point = GetVertex(corner).Point;
            var beside = new Point3d(point.X, point.Y, point.Z + radius);
            var inside = new Point3d(point.X + (point.X == pocket.Minimum.X ? radius : -radius),
                point.Y + (point.Y == pocket.Minimum.Y ? radius : -radius), point.Z);
            var inserted = new BrepVertexId(_vertices.Length + floorVertex.Count);
            mitreEdges.Add(PocketSiteKey(corner, inserted), new(_edges.Length + 4 + floorVertex.Count));
            floorVertex.Add(corner, inserted);
            cornerByPoint.Add(beside, corner);
            cornerByPoint.Add(inside, inserted);
            vertices[corner.Index] = vertices[corner.Index] with { Point = beside };
            vertices[inserted.Index] = new(inside);

            var old = GetEdge(upright);
            var line = (LineSegment3d)old.Curve;
            var cut = line.ClosestPointTo(beside).Parameter;
            if (!(old.Interval.Min < cut && cut < old.Interval.Max) ||
                !CurveGapQueries.TryBoundPointDistance(line.Evaluate(cut), beside, out var gap) || gap > pocket.Roundoff)
                return false;
            var interval = old.StartVertex == corner ? new ParameterInterval(cut, old.Interval.Max) : new(old.Interval.Min, cut);
            edges[upright.Index] = (old with { Interval = interval }).WithNativeCarrier(old.IsNativeBareLine, old.NativeLineBasis);
            changed.Add(upright);
        }

        var wallGuides = new Dictionary<(BrepVertexId, BrepVertexId), BrepEdgeId>();
        var floorGuides = new Dictionary<(BrepVertexId, BrepVertexId), BrepEdgeId>();
        var floorRail = new Dictionary<BrepEdgeId, BrepEdgeId>();
        for (var i = 0; i < pocket.Sides.Length; i++)
        {
            var guide = pocket.Sides[i].Guide;
            var old = GetEdge(guide);
            var from = old.StartVertex!.Value;
            var to = old.EndVertex!.Value;
            var first = floorVertex[from];
            var last = floorVertex[to];
            var newRail = new BrepEdgeId(_edges.Length + i);
            wallGuides.Add(PocketSiteKey(from, to), guide);
            floorGuides.Add(PocketSiteKey(first, last), newRail);
            floorRail.Add(guide, newRail);
            edges[guide.Index] = old with { Curve = new LineSegment3d(vertices[from.Index].Point, vertices[to.Index].Point) };
            edges[newRail.Index] = new(new LineSegment3d(vertices[first.Index].Point, vertices[last.Index].Point), new(0, 1), first, last)
            {
                RayTraversalIsReversed = old.RayTraversalIsReversed,
            };
            changed.Add(guide);
            changed.Add(newRail);
        }

        var donorWalls = new Dictionary<BrepEdgeId, (BrepFaceId Face, BrepTrim[] Trims)>();
        var sourcedMitres = new HashSet<BrepEdgeId>();
        for (var i = 0; i < donor._faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var donorFace = donor._faces[i];
            if (donorFace.SurfaceLabel is not CylinderFaceLabel cylinder)
                continue;
            if (cylinder.Radius != radius || donorFace.Loops is not [var loop] || donor.GetLoop(loop).TrimCount != 4 ||
                donor.GetLoop(loop).Edges is not [_, _, _, _])
                return false;
            var trims = donor.GetLoop(loop).Edges.ToArray();
            var wallId = default(BrepEdgeId?);
            var remapped = new BrepTrim[4];
            for (var j = 0; j < trims.Length; j++)
            {
                var use = trims[j];
                var edge = donor.GetEdge(use.Edge);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || use.ParameterCurve is not { } uv ||
                    !cornerByPoint.TryGetValue(donor.GetVertex(start).Point, out var from) ||
                    !cornerByPoint.TryGetValue(donor.GetVertex(end).Point, out var to) || from == to)
                    return false;
                var key = PocketSiteKey(from, to);
                if (mitreEdges.TryGetValue(key, out var mitre))
                {
                    if (sourcedMitres.Add(mitre))
                    {
                        edges[mitre.Index] = edge with { StartVertex = from, EndVertex = to };
                        changed.Add(mitre);
                    }
                    else if (!ReferenceEquals(edges[mitre.Index].Curve, edge.Curve) || edges[mitre.Index].StartVertex != from ||
                        edges[mitre.Index].EndVertex != to)
                        return false;
                    remapped[j] = new(mitre, null, use.IsReversed, uv);
                    continue;
                }

                BrepEdgeId rail;
                if (wallGuides.TryGetValue(key, out rail))
                {
                    if (wallId.HasValue)
                        return false;
                    wallId = rail;
                }
                else if (!floorGuides.TryGetValue(key, out rail))
                    return false;
                if (edge.Curve is not LineSegment3d || edge.Interval != edges[rail.Index].Interval || uv is not LineSegment3d line)
                    return false;
                var flip = edges[rail.Index].StartVertex != from;
                remapped[j] = new(rail, null, flip ^ use.IsReversed, flip ? new LineSegment3d(line.End, line.Start) : line);
            }
            if (wallId is not { } wall || !donorWalls.TryAdd(wall, (new(i), remapped)))
                return false;
        }
        if (donorWalls.Count != 4 || sourcedMitres.Count != 4)
            return false;

        var floorSlots = GetLoop(pocket.Loop).Edges.ToArray();
        var shellSides = new BrepFaceUse[4];
        for (var i = 0; i < pocket.Sides.Length; i++)
        {
            var side = pocket.Sides[i];
            var guide = side.Guide;
            var lower = floorRail[guide];
            if (!TryProjectPocketRail(pocket.Face, pocket.Plane, edges[lower.Index], out var floorUv) ||
                !TryProjectPocketRail(side.Wall, side.Plane, edges[guide.Index], out var wallUv))
                return false;
            floorSlots[i] = floorSlots[i] with { Edge = lower, ParameterCurve = floorUv };
            var sourceLoop = GetLoop(side.Loop);
            var wallSlots = new BrepTrim[4];
            for (var j = 0; j < wallSlots.Length; j++)
            {
                var trim = wallSlots[j] = sourceLoop.GetTrim(j);
                if (trim.Edge == side.Lip)
                    continue;
                if (trim.Edge == guide)
                    wallSlots[j] = trim with { ParameterCurve = wallUv };
                else if (trim.Edge is { } vertical && changed.Contains(vertical) && trim.ParameterCurve is { } uv)
                    wallSlots[j] = trim with { ParameterCurve = new BoundedUvCurve(uv is BoundedUvCurve bounded ? bounded.Source : uv,
                        edges[vertical.Index].Interval) };
                else
                    return false;
            }
            loops[side.Loop.Index] = new(wallSlots);
            var (fromDonor, donated) = donorWalls[guide];
            var fromWall = wallSlots.Single(use => use.Edge == guide);
            var toWall = donated.Single(use => use.Edge == guide);
            var outward = !(fromWall.IsReversed ^ ReadOutwardFaceUse(side.Wall).IsReversed) ^ toWall.IsReversed;
            if (outward == donor.ReadOutwardFaceUse(fromDonor).IsReversed)
                return false;
            var round = new BrepFaceId(_faces.Length + i);
            var roundLoop = new BrepLoopId(_loops.Length + i);
            loops[roundLoop.Index] = new(donated);
            faces[round.Index] = donor.GetFace(fromDonor).WithLoops([roundLoop], outward);
            shellSides[i] = new(round, outward);
        }
        loops[pocket.Loop.Index] = new(floorSlots);

        var shells = new BrepShell[_shells.Length];
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = _shells[i];
            if (!shell.Faces.ToArray().Any(use => use.Face == pocket.Face))
                return false;
            var sides = GetRegion(shell.Region).IsVoid ? shellSides : Array.ConvertAll(shellSides, item => item with { IsReversed = !item.IsReversed });
            shells[i] = new(shell.Region, [.. shell.Faces, .. sides], shell.WireEdges.ToArray(), shell.Vertex);
        }
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < _edges.Length; i++)
            if (!wallGuides.ContainsValue(new(i)))
                radial[i] = GetAuthoredRadialUses(i);
        var candidate = new Brep(vertices, edges, loops, faces, shells, _regions, radial, tolerance: Tolerance);
        foreach (var id in changed)
        {
            token.ThrowIfCancellationRequested();
            if (!candidate.HasPocketPairedLift(id, tolerance, token))
                return false;
        }
        var contacts = floorVertex.Keys.Concat(floorVertex.Values).ToArray();
        if (!ExactRoundBuilder.TryCoverTaperedWedgeRoundoff(candidate, contacts, pocket.Roundoff, out var covered))
            return false;
        var sewn = new Brep(covered, edges, loops, faces, shells, _regions, radial, tolerance: Tolerance).ReanchorAuthoredRadialUses(token);
        if (!sewn.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !sewn.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        rounded = sewn;
        return true;
    }

    private bool TryProjectPocketRail(BrepFaceId owner, PlanarSurface3d plane, BrepEdge edge, [NotNullWhen(true)] out LineSegment3d? uv)
    {
        uv = null;
        if (edge.Curve is not LineSegment3d line)
            return false;
        var u = plane.GetParameters(line.Start);
        var v = plane.GetParameters(line.End);
        if (GetFace(owner).ModeledDomain is not { } window || !window.Contains(u) || !window.Contains(v) || u == v)
            return false;
        uv = new(new(u.X, u.Y, 0), new(v.X, v.Y, 0));
        return true;
    }

    private static (BrepVertexId, BrepVertexId) PocketSiteKey(BrepVertexId first, BrepVertexId second) =>
        first.Index < second.Index ? (first, second) : (second, first);

    private bool HasPocketPairedLift(BrepEdgeId id, double tolerance, CancellationToken token)
    {
        if (GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face || !HasClock(a) || !HasClock(b))
            return false;
        return TryBoundEdgeTrimGap(id, tolerance, out var bound, token) && bound <= tolerance;

        bool HasClock(BrepEdgeUseReference use)
        {
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            return trim.Edge == id && trim.ParameterCurve is { } uv && GetEdge(id).Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd);
        }
    }
}
