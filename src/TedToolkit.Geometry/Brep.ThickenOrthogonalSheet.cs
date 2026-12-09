// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the inward two-wall sheet continuation in SolidCore's offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryThickenInwardOrthogonalSheet(double thickness, double? tolerance, CancellationToken cancellationToken)
    {
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        var wall = Math.Abs(thickness);
        if (!(wall <= 1e6 && wall >= 2 * reach && reach > 0 && double.IsFinite(reach)) ||
            (_faces.Length, _edges.Length, _vertices.Length, _shells.Length) != (2, 7, 6, 1))
            return null;
        var shell = _shells[0];
        var sides = shell.Faces.ToArray();
        // Native import can list both sides explicitly. Other sheet records can supply the opposites on import.
        if (shell.Vertex is not null || !shell.WireEdges.IsEmpty || !GetRegion(shell.Region).IsExterior || sides.Length != 4 ||
            !sides.Contains(new(new(0), false)) || !sides.Contains(new(new(0), true)) ||
            !sides.Contains(new(new(1), false)) || !sides.Contains(new(new(1), true)))
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            var proof = reach / 64;
            if (!(proof > 0) || !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            BrepEdgeId? shared = null;
            for (var i = 0; i < _edges.Length; i++)
            {
                BrepEdgeId id = new(i);
                var edge = _edges[i];
                if (edge is not { Curve: LineSegment3d line, CurveLabel: null, StartVertex: { } start, EndVertex: { } end } ||
                    edge.Interval != new ParameterInterval(0, 1) || start == end ||
                    !OrthogonalSheetPointsAgree(line.Start, GetVertex(start).Point, proof) ||
                    !OrthogonalSheetPointsAgree(line.End, GetVertex(end).Point, proof) ||
                    !TryBoundEdgeTrimGap(id, proof, out _, cancellationToken))
                    return null;
                var uses = GetRadialEdgeUses(id);
                if (uses.Length == 1)
                    continue;
                if (shared.HasValue || uses is not [var first, var last] || first.Face == last.Face || first.IsUpper == last.IsUpper ||
                    first.LoopIndex != 0 || last.LoopIndex != 0)
                    return null;
                shared = id;
            }
            if (shared is not { } seam)
                return null;
            var seamEdge = GetEdge(seam);
            var near = seamEdge.StartVertex!.Value;
            var far = seamEdge.EndVertex!.Value;
            var p = GetVertex(near).Point;
            var q = GetVertex(far).Point;
            if (!q.OffsetFrom(p).TryGetLengthAndDirection(out var length, out var axis) ||
                !TryReadOrthogonalStrip(_faces[0], seam, near, far, p, q, axis, proof, out var a) ||
                !TryReadOrthogonalStrip(_faces[1], seam, near, far, p, q, axis, proof, out var b))
                return null;
            var scale = Math.Max(length, Math.Max(a.Width, b.Width));
            var limit = ((RoundedInterval)wall).TightAdd(((RoundedInterval)proof).TightMultiply(4)).High;
            if (!(limit < Math.Min(a.Width, b.Width)) ||
                !SameInward(MoveDirection(new(0), a.Normal), b.Along) || !SameInward(MoveDirection(new(1), b.Normal), a.Along))
                return null;

            // Each inward slab reaches into the other along its full width at the seam.
            // A single profile keeps that overlap once and leaves the two original walls on the exterior.
            var outline = new[]
            {
                a.FreeCorner, p, b.FreeCorner, b.FreeCorner.Along(a.Along, wall),
                p.Along(a.Along, wall).Along(b.Along, wall), a.FreeCorner.Along(b.Along, wall),
            };
            var profile = new BSplineCurve[outline.Length];
            for (var i = 0; i < profile.Length; i++)
            {
                var start = outline[i];
                var end = outline[(i + 1) % outline.Length];
                if (!start.IsFinite || !(end.OffsetFrom(start).Length > 4 * proof))
                    return null;
                profile[i] = new LineSegment3d(start, end).ToBSplineCurve();
            }
            var swept = BrepPrimitives.CreateLinearSweep(profile, axis, length, tolerance: reach).WithTolerance(reach);
            return TryRestoreOrthogonalSheetBoundary(swept, proof, cancellationToken);

            Vector3d MoveDirection(BrepFaceId id, Vector3d normal)
            {
                // The first exterior occurrence supplies the sheet's authored sense. Its outward
                // normal is opposite the side convention used by the region shell.
                var primary = Array.Find(sides, use => use.Face == id);
                return normal.Scale(Math.CopySign(1, primary.IsReversed ? thickness : -thickness));
            }

            bool SameInward(Vector3d direction, Vector3d neighbor) =>
                (new RoundedVector3d(direction) - new RoundedVector3d(neighbor)).ScaledLength().TightMultiply(scale).High <= proof;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return null;
        }
    }

    private readonly record struct OrthogonalStrip(Point3d FreeCorner, Vector3d Along, Vector3d Normal, double Width);

    private bool TryReadOrthogonalStrip(BrepFace face, BrepEdgeId seam, BrepVertexId near, BrepVertexId far, Point3d p, Point3d q,
        Vector3d axis, double proof, out OrthogonalStrip strip)
    {
        strip = default;
        if (face is not { Plane: { } plane, Loops.Length: 1, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            return false;
        var loop = GetLoop(face.Loops[0]);
        if (loop.TrimCount != 4 || loop.Edges.Length != 4)
            return false;
        var ids = loop.Edges.ToArray().Select(use => use.Edge).ToArray();
        if (ids.Distinct().Count() != 4 || !ids.Contains(seam))
            return false;
        var ends = ids.SelectMany(id => new[] { GetEdge(id).StartVertex!.Value, GetEdge(id).EndVertex!.Value }).Distinct().ToArray();
        if (ends.Length != 4)
            return false;
        var away = ends.Where(v => v != near && v != far).ToArray();
        if (away.Length != 2)
            return false;
        if (GetVertex(away[0]).Point.GetSignedProjection(p, axis) > GetVertex(away[1]).Point.GetSignedProjection(p, axis))
            (away[0], away[1]) = (away[1], away[0]);
        var point = GetVertex(away[0]).Point;
        var direction = point.OffsetFrom(p);
        if (!direction.TryGetLengthAndDirection(out var width, out var along) ||
            Math.Abs(direction.Dot(axis)) > proof ||
            !OrthogonalSheetPointsAgree(GetVertex(away[1]).Point, q.Along(direction, 1), proof) ||
            !ids.Any(id => OrthogonalSheetEdgeJoins(GetEdge(id), near, away[0])) ||
            !ids.Any(id => OrthogonalSheetEdgeJoins(GetEdge(id), far, away[1])) ||
            !ids.Any(id => OrthogonalSheetEdgeJoins(GetEdge(id), away[0], away[1])))
            return false;
        strip = new(point, along, normal, width);
        return true;
    }

    private Brep? TryRestoreOrthogonalSheetBoundary(Brep swept, double proof, CancellationToken cancellationToken)
    {
        if ((swept.Faces.Length, swept.Edges.Length, swept.Vertices.Length, swept.Shells.Length) != (8, 18, 12, 2))
            return null;
        var vertices = swept.Vertices.ToArray();
        var edges = swept.Edges.ToArray();
        var faces = swept.Faces.ToArray();
        var loops = swept.Loops.ToArray();
        var vertexMap = new BrepVertexId[_vertices.Length];
        var vertexTargets = new HashSet<int>();
        for (var i = 0; i < _vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var original = _vertices[i];
            var matches = Enumerable.Range(0, vertices.Length)
                .Where(j => OrthogonalSheetPointsAgree(original.Point, vertices[j].Point, proof)).ToArray();
            if (matches is not [var match] || !vertexTargets.Add(match))
                return null;
            vertexMap[i] = new(match);
            vertices[match] = original;
        }
        var edgeMap = new BrepEdgeId[_edges.Length];
        var reversedEdges = new Dictionary<BrepEdgeId, bool>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var original = _edges[i];
            var start = vertexMap[original.StartVertex!.Value.Index];
            var end = vertexMap[original.EndVertex!.Value.Index];
            var matches = Enumerable.Range(0, edges.Length).Where(j => OrthogonalSheetEdgeJoins(edges[j], start, end)).ToArray();
            if (matches is not [var match] || !reversedEdges.TryAdd(new(match), edges[match].StartVertex != start))
                return null;
            edgeMap[i] = new(match);
            edges[match] = original with { StartVertex = start, EndVertex = end };
        }
        var retained = new Dictionary<int, (BrepFace Face, int Loop, bool Reverse)>();
        foreach (var face in _faces)
        {
            var oldLoop = GetLoop(face.Loops[0]);
            var edgeSet = oldLoop.Edges.ToArray().Select(use => edgeMap[use.Edge.Index]).ToHashSet();
            var matches = Enumerable.Range(0, faces.Length).Where(index =>
                faces[index].Loops.Length == 1 && edgeSet.SetEquals(loops[faces[index].Loops[0].Index].Edges.ToArray().Select(use => use.Edge))).ToArray();
            if (matches is not [var match])
                return null;
            var slot = faces[match].Loops[0].Index;
            var generated = loops[slot].Edges.ToArray().ToDictionary(use => use.Edge);
            var authored = new BrepTrim[oldLoop.TrimCount];
            bool? changeSide = null;
            for (var i = 0; i < authored.Length; i++)
            {
                var trim = oldLoop.GetTrim(i);
                var edge = edgeMap[trim.Edge!.Value.Index];
                var flip = generated[edge].IsReversed ^ reversedEdges[edge] ^ trim.IsReversed;
                if (changeSide.HasValue && changeSide != flip)
                    return null;
                changeSide = flip;
                authored[i] = trim with { Edge = edge };
            }
            if (changeSide is not { } reverse || !retained.TryAdd(match, (face, slot, reverse)))
                return null;
            loops[slot] = new(authored);
        }
        var retainedLoops = retained.Values.Select(value => value.Loop).ToHashSet();
        for (var i = 0; i < loops.Length; i++)
        {
            if (retainedLoops.Contains(i))
                continue;
            var loop = loops[i];
            var trims = new BrepTrim[loop.TrimCount];
            for (var j = 0; j < trims.Length; j++)
            {
                var trim = loop.GetTrim(j);
                if (trim.Edge is { } edge && reversedEdges.TryGetValue(edge, out var reverse))
                {
                    var before = swept.GetEdge(edge).Interval;
                    var after = edges[edge.Index].Interval;
                    if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, before) is not { Degree: 1, ControlPoints.Length: 2 } form)
                        return null;
                    var uv = (reverse ? form.Reverse() : form).Reparameterize(after);
                    trim = trim with { IsReversed = trim.IsReversed ^ reverse, ParameterCurve = uv };
                }
                trims[j] = trim;
            }
            loops[i] = new(trims);
        }
        var shells = swept.Shells.ToArray();
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var material = !swept.GetRegion(shell.Region).IsVoid;
            var sides = shell.Faces.ToArray();
            for (var j = 0; j < sides.Length; j++)
            {
                var side = sides[j];
                if (!retained.TryGetValue(side.Face.Index, out var copy))
                    continue;
                var flip = side.IsReversed ^ copy.Reverse;
                sides[j] = side with { IsReversed = flip };
                if (material)
                    faces[side.Face.Index] = copy.Face.WithLoops([new(copy.Loop)], flip);
            }
            shells[i] = new(shell.Region, sides);
        }
        var result = new Brep(vertices, edges, loops, faces, shells, swept.Regions.ToArray(), swept.Tolerance);
        foreach (var id in edgeMap)
            if (!result.TryBoundEdgeTrimGap(id, proof, out _, cancellationToken))
                return null;
        return result.IsManifoldSolid && result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid
            ? result : null;
    }

    private static bool OrthogonalSheetPointsAgree(Point3d a, Point3d b, double proof) =>
        (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().High <= proof;

    private static bool OrthogonalSheetEdgeJoins(BrepEdge edge, BrepVertexId a, BrepVertexId b) =>
        edge.StartVertex == a && edge.EndVertex == b || edge.StartVertex == b && edge.EndVertex == a;
}
