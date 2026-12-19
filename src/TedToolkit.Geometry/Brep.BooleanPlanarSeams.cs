// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boolean_post_process in boolean/merge/p1.rs and affine cases of
// is_topological_without_growth in topology/edge.rs and is_topological_vertex in topology/vertex.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep RemovePlanarBooleanSeams(IEnumerable<BrepEdgeId> interfaceEdges, CancellationToken cancellationToken,
        ShellLineage? lineage = null, BrepBooleanTrace? provenance = null)
    {
        var sides = _shells[0].Faces.ToArray();
        var uses = new BrepEdgeUse[_faces.Length][];
        var adjacent = new (int First, int Second)[_edges.Length];
        Array.Fill(adjacent, (-1, -1));
        var groups = Enumerable.Range(0, _faces.Length).Select(i => new List<int> { i }).ToArray();
        var owners = Enumerable.Range(0, _faces.Length).ToArray();
        var planes = new PlanarSurface3d?[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            uses[i] = face.Loops.ToArray().SelectMany(loop => GetLoop(loop).Edges.ToArray()).ToArray();
            planes[i] = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
            foreach (var use in uses[i])
            {
                ref var pair = ref adjacent[use.Edge.Index];
                if (pair.First < 0)
                    pair.First = i;
                else
                    pair.Second = i;
            }
        }

        // SolidCore checks live intersection edges and the endpoints of edges deleted by the merge.
        var verticesToCheck = new HashSet<BrepVertexId>();
        var anyMerge = false;
        foreach (var id in interfaceEdges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            verticesToCheck.Add(edge.StartVertex!.Value);
            verticesToCheck.Add(edge.EndVertex!.Value);
            var (a, b) = adjacent[id.Index];
            var first = Math.Min(owners[a], owners[b]);
            var second = Math.Max(owners[a], owners[b]);
            if (first == second || edge.MassAttribute.HasValue || !CanRemoveSeam(first, second))
                continue;
            foreach (var member in groups[second])
                owners[member] = first;
            groups[first].AddRange(groups[second]);
            groups[second].Clear();
            anyMerge = true;
        }
        var circularSeamOwners = new bool[_faces.Length];
        var remaining = new List<BrepEdgeId>?[_vertices.Length];
        for (var i = 0; i < adjacent.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (first, second) = adjacent[i];
            var edge = _edges[i];
            if (first != second && owners[first] == owners[second])
            {
                if (edge.MassAttribute.HasValue)
                    return this;
                if (edge.CurveLabel is not null)
                {
                    var owner = owners[first];
                    if (!CanRemoveCircularSeam(edge, owner))
                        return this;
                    circularSeamOwners[owner] = true;
                }
                verticesToCheck.Add(edge.StartVertex!.Value);
                verticesToCheck.Add(edge.EndVertex!.Value);
                continue;
            }
            (remaining[edge.StartVertex!.Value.Index] ??= []).Add(new(i));
            (remaining[edge.EndVertex!.Value.Index] ??= []).Add(new(i));
        }

        // Joining affine edges can remove a two-edge vertex when the two lines continue through it.
        var removedVertices = new HashSet<BrepVertexId>();
        var joins = provenance is null ? null : new List<BrepPlanarBooleanJoin>();
        foreach (var vertex in verticesToCheck)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (remaining[vertex.Index] is not { Count: 2 } pair || GetVertex(vertex).MassAttribute.HasValue)
                continue;
            var a = GetEdge(pair[0]);
            var b = GetEdge(pair[1]);
            var aFaces = adjacent[pair[0].Index];
            var bFaces = adjacent[pair[1].Index];
            var point = GetVertex(vertex).Point;
            if (a.MassAttribute != b.MassAttribute || a.CurveLabel is not null || b.CurveLabel is not null ||
                !IsAffineBooleanEdge(a.Curve) || !IsAffineBooleanEdge(b.Curve) ||
                planes[aFaces.First] is null || planes[aFaces.Second] is null ||
                planes[bFaces.First] is null || planes[bFaces.Second] is null ||
                !GetVertex(OtherEnd(a, vertex)).Point.OffsetFrom(point).TryNormalizeDirection(out var left) ||
                !GetVertex(OtherEnd(b, vertex)).Point.OffsetFrom(point).TryNormalizeDirection(out var right) ||
                left.Dot(right) >= 0 || left.Cross(right).Length > 1e-12)
                continue;
            removedVertices.Add(vertex);
            if (joins is not null)
            {
                joins.Add(new(vertex.Index,
                    new(pair[0].Index, OtherEnd(a, vertex).Index, a.Curve.ApproximateLength(5, a.Interval)),
                    new(pair[1].Index, OtherEnd(b, vertex).Index, b.Curve.ApproximateLength(5, b.Interval))));
            }
        }
        if (!anyMerge && removedVertices.Count == 0)
            return this;

        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var exterior = new List<BrepFaceUse>();
        var vertexMap = new Dictionary<BrepVertexId, BrepVertexId>();
        var edgeMap = new Dictionary<BrepEdgeId, BrepEdgeId>();
        for (var i = 0; i < groups.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var group = groups[i];
            if (group.Count == 0)
                continue;
            var face = _faces[i];
            var reversed = sides[i].IsReversed;
            // Untouched faces can carry singular trims and two uses of a periodic seam.
            if (group.Count == 1 && !uses[i].Any(use => removedVertices.Contains(Start(use)) || removedVertices.Contains(End(use))))
            {
                var retainedLoops = new BrepLoopId[face.Loops.Length];
                for (var j = 0; j < retainedLoops.Length; j++)
                {
                    var loop = GetLoop(face.Loops[j]);
                    var trims = new BrepTrim[loop.TrimCount];
                    for (var t = 0; t < trims.Length; t++)
                    {
                        var trim = loop.GetTrim(t);
                        if (trim.Edge is { } id)
                            trim = trim with { Edge = CopyUnchangedEdge(id) };
                        else if (trim.SingularVertex is { } pole)
                            trim = trim with { SingularVertex = MapVertex(pole) };
                        trims[t] = trim;
                    }
                    retainedLoops[j] = new(loops.Count);
                    loops.Add(new(trims, loop.Vertex is { } point ? MapVertex(point) : null));
                }
                exterior.Add(new(new(faces.Count), reversed));
                faces.Add(face.WithLoops(retainedLoops));
                continue;
            }
            if (planes[i] is not { } plane)
                return this;
            var boundary = new Dictionary<BrepVertexId, BrepEdgeUse>();
            foreach (var member in group)
                foreach (var use in uses[member])
                {
                    var (first, second) = adjacent[use.Edge.Index];
                    if (first != second && owners[first] == owners[second])
                        continue;
                    var directed = use with { IsReversed = use.IsReversed ^ (reversed != sides[member].IsReversed) };
                    if (!boundary.TryAdd(Start(directed), directed))
                        return this;
                }

            var rebuilt = group.Count > 1;
            var bounds = face.Surface.ActiveSurfaceBounds;
            var rings = new List<(BrepLoop Loop, double Area)>();
            while (boundary.Count > 0)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var start = boundary.Keys.FirstOrDefault(vertex => !removedVertices.Contains(vertex), new BrepVertexId(-1));
                if (start.Index < 0)
                    return this;
                var next = start;
                var ring = new List<BrepEdgeUse>();
                var area = 0d;
                var closedCircle = false;
                var curved = false;
                var anchor = plane.GetParameters(GetVertex(start).Point);
                do
                {
                    var chain = new List<BrepEdgeUse>();
                    var from = next;
                    do
                    {
                        if (!boundary.Remove(next, out var use))
                            return this;
                        chain.Add(use);
                        next = End(use);
                    } while (removedVertices.Contains(next));
                    if (from == next)
                    {
                        closedCircle = ring.Count == 0 && chain is [var circleUse] &&
                            GetEdge(circleUse.Edge).CurveLabel is Circle3d;
                        if (!closedCircle)
                            return this;
                    }
                    if (!TryCopyEdge(chain, from, next, out var id))
                        return this;

                    var result = edges[id.Index];
                    var trim = chain[0].ParameterCurve;
                    if (group.Count > 1 || chain.Count > 1)
                    {
                        rebuilt = true;
                        var parameters = ProjectControlBoundary(result, plane, bounds, id);
                        foreach (var uv in parameters.ControlPoints)
                            bounds = bounds.Include(new(uv.X, uv.Y));
                        trim = parameters;
                    }
                    var u = trim.Evaluate(trim.DomainStart);
                    var v = trim.Evaluate(trim.DomainEnd);
                    bounds = bounds.Include(new(u.X, u.Y)).Include(new(v.X, v.Y));
                    var goesBack = closedCircle ? chain[0].IsReversed : result.StartVertex != vertexMap[from];
                    var cross = (u.X - anchor.X) * (v.Y - anchor.Y) - (u.Y - anchor.Y) * (v.X - anchor.X);
                    area += goesBack ? -cross : cross;
                    curved |= circularSeamOwners[i] && !IsAffineBooleanEdge(trim);
                    ring.Add(new(id, goesBack, trim));
                } while (next != start);
                if (ring.Count < 3 && !closedCircle)
                    return this;
                var loop = new BrepLoop(ring.ToArray());
                if (closedCircle || curved)
                {
                    // Circular seam removal can leave rings whose chord area does not identify the outer loop.
                    // Sign those projected boundaries without changing the ordinary planar merge path.
                    var winding = ReadLoopOrientation(loop, FaceUvRegion.ReadResolution(bounds), cancellationToken,
                        requireConnected: true, out _);
                    area = winding switch
                    {
                        BrepLoopOrientation.Counterclockwise => 1,
                        BrepLoopOrientation.Clockwise => -1,
                        _ => 0,
                    };
                }
                if (!double.IsFinite(area) || area == 0)
                    return this;
                rings.Add((loop, area));
            }
            if (rings.Count(ring => ring.Area > 0) != 1)
                return this;
            var loopIds = rings.OrderByDescending(ring => ring.Area).Select(ring =>
            {
                var id = new BrepLoopId(loops.Count);
                loops.Add(ring.Loop);
                return id;
            }).ToArray();
            exterior.Add(new(new(faces.Count), reversed));
            var updated = rebuilt ? new BrepFace(plane, bounds, loopIds, reversed, face.MassAttribute) : face.WithLoops(loopIds);
            faces.Add(rebuilt && face.SurfaceLabel is { } label ? updated.WithSurfaceLabel(label) : updated);
        }

        lineage?.Compact(groups, edgeMap, edges.Count);
        if (joins is not null)
        {
            var edgeGroups = edgeMap.GroupBy(pair => pair.Value.Index).OrderBy(group => group.Key)
                .Select(group => group.Select(pair => pair.Key.Index).ToArray()).ToArray();
            var vertexSources = vertexMap.OrderBy(pair => pair.Value.Index).Select(pair => pair.Key.Index).ToArray();
            provenance!.PlanarCleanup = new(groups.Where(group => group.Count != 0).ToArray(), edgeGroups, vertexSources, joins);
        }
        return new([.. vertices], [.. edges], [.. loops], [.. faces], [new(new(0), [.. exterior])], [new(true, [new(0)])], Tolerance);

        bool CanRemoveCircularSeam(BrepEdge edge, int cover)
        {
            if (edge.CurveLabel is not Circle3d || edge.HeldEdgeOrder is not null ||
                planes[cover] is not { } plane || !TryGetNormal(plane, sides[cover].IsReversed, out var normal))
                return false;
            BSplineCurve? spline;
            try
            {
                spline = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
            if (spline is null)
                return false;
            foreach (var weight in spline.Weights)
                if (!(weight > 0 && double.IsFinite(weight)))
                    return false;
            var origin = new RoundedVector3d(plane.Origin);
            var direction = new RoundedVector3d(normal);
            var limit = Tolerance * .0005;
            foreach (var point in spline.ControlPoints)
                if (!((new RoundedVector3d(point) - origin).Dot(direction).Magnitude <= limit))
                    return false;
            return true;
        }

        bool CanRemoveSeam(int first, int second)
        {
            var a = _faces[first];
            var b = _faces[second];
            var cover = planes[first];
            var other = planes[second];
            if (a.MassAttribute != b.MassAttribute || a.SurfaceLabel is not null || b.SurfaceLabel is not null ||
                cover is null || other is null || !TryGetNormal(cover, sides[first].IsReversed, out var normal) ||
                !TryGetNormal(other, sides[second].IsReversed, out var otherNormal) ||
                normal.Dot(otherNormal) <= 0 || normal.Cross(otherNormal).Length > 1e-12)
                return false;
            var limit = Tolerance * .0005;
            foreach (var member in groups[second])
                foreach (var use in uses[member])
                {
                    var edge = GetEdge(use.Edge);
                    if (!(Math.Abs(edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(cover.Origin).Dot(normal)) <= limit) ||
                        !(Math.Abs(edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(cover.Origin).Dot(normal)) <= limit))
                        return false;
                }
            return true;
        }

        bool TryCopyEdge(List<BrepEdgeUse> chain, BrepVertexId from, BrepVertexId to, out BrepEdgeId id)
        {
            var source = chain[0].Edge;
            var edge = GetEdge(source);
            if (edgeMap.TryGetValue(source, out id))
            {
                var copy = edges[id.Index];
                var mappedId = id;
                return chain.All(part => edgeMap.TryGetValue(part.Edge, out var mapped) && mapped == mappedId) &&
                    ((MapVertex(from), MapVertex(to)) == (copy.StartVertex, copy.EndVertex) ||
                        (MapVertex(to), MapVertex(from)) == (copy.StartVertex, copy.EndVertex));
            }
            if (chain.Any(part => edgeMap.ContainsKey(part.Edge)))
                return false;
            if (chain.Count > 1)
            {
                var start = GetVertex(from).Point;
                var end = GetVertex(to).Point;
                if (!end.OffsetFrom(start).TryNormalizeDirection(out var axis))
                    return false;
                var length = end.OffsetFrom(start).Length;
                var zone = Tolerance;
                foreach (var part in chain)
                {
                    var existing = GetEdge(part.Edge);
                    var gap = Math.Max(Gap(existing.Curve.Evaluate(existing.Interval.Min)), Gap(existing.Curve.Evaluate(existing.Interval.Max)));
                    var needed = existing.Tolerance + gap;
                    if (!(gap <= Tolerance) || !double.IsFinite(needed))
                        return false;
                    zone = Math.Max(zone, needed);
                }
                edge = new(new LineSegment3d(start, end), new(0, 1), from, to) { Tolerance = zone, MassAttribute = edge.MassAttribute };

                double Gap(Point3d point) =>
                    point.OffsetFrom(start.Along(axis, Math.Clamp(point.OffsetFrom(start).Dot(axis), 0, length))).Length;
            }
            id = new(edges.Count);
            foreach (var part in chain)
                edgeMap.Add(part.Edge, id);
            edges.Add(edge with { StartVertex = MapVertex(edge.StartVertex!.Value), EndVertex = MapVertex(edge.EndVertex!.Value) });
            return true;
        }

        BrepEdgeId CopyUnchangedEdge(BrepEdgeId source)
        {
            if (edgeMap.TryGetValue(source, out var id))
                return id;
            var edge = GetEdge(source);
            id = new(edges.Count);
            edgeMap.Add(source, id);
            edges.Add(edge with { StartVertex = MapVertex(edge.StartVertex!.Value), EndVertex = MapVertex(edge.EndVertex!.Value) });
            return id;
        }

        BrepVertexId MapVertex(BrepVertexId id)
        {
            if (!vertexMap.TryGetValue(id, out var mapped))
            {
                vertexMap.Add(id, mapped = new(vertices.Count));
                vertices.Add(GetVertex(id));
            }
            return mapped;
        }

        BrepVertexId Start(BrepEdgeUse use) => (use.IsReversed ? GetEdge(use.Edge).EndVertex : GetEdge(use.Edge).StartVertex)!.Value;
        BrepVertexId End(BrepEdgeUse use) => (use.IsReversed ? GetEdge(use.Edge).StartVertex : GetEdge(use.Edge).EndVertex)!.Value;

        static BrepVertexId OtherEnd(BrepEdge edge, BrepVertexId vertex) =>
            (edge.StartVertex == vertex ? edge.EndVertex : edge.StartVertex)!.Value;

        static bool TryGetNormal(PlanarSurface3d plane, bool reversed, out Vector3d normal) =>
            plane.AxisU.Cross(plane.AxisV).Scale(reversed ? -1 : 1).TryNormalizeDirection(out normal);
    }
}
