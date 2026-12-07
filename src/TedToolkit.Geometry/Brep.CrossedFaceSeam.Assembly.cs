// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the seam interval joins in topology/face/p4.rs and topology/face/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryAssembleSeamSplit(BrepFaceId face, SurfaceParameterAxis axis, Bounds2d domain,
        List<FaceSeamCrossing> crossings, BrepVertexId[] vertices, bool wrapLiftedTrims, bool deferTransverseSeam,
        Dictionary<BrepEdgeId, ParameterInterval>? coincident,
        out Brep body, out BrepFaceId[] newFaces, CancellationToken cancellationToken)
    {
        body = this;
        newFaces = [];
        var source = GetFace(face);
        var surface = source.Surface;
        var alongU = axis == SurfaceParameterAxis.U;
        var wrap = alongU ? domain.U : domain.V;
        var vary = alongU ? domain.V : domain.U;
        SurfaceParameterAxis? liftedAxis = deferTransverseSeam
            ? (alongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U)
            : null;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var firstEdge = _edges.Length;
        var seamCurve = alongU ? surface.CreateIsoCurveAtU(wrap.Min) : surface.CreateIsoCurveAtV(wrap.Min);
        var edges = new List<BrepEdge>(_edges);
        var seamEdges = new BrepEdgeId[crossings.Count / 2][];
        var seamUses = new List<List<BrepEdgeUseReference>>();
        var joinedPoints = new HashSet<BrepLoopId>();
        var innerPoints = source.Loops.ToArray().Skip(1).Where(id => GetLoop(id).Vertex.HasValue).ToArray();
        // Interior boundary crossings alternate between entering and leaving the retained face along the seam.
        for (var i = 0; i < seamEdges.Length; i++)
        {
            var range = new ParameterInterval(crossings[2 * i].Along, crossings[2 * i + 1].Along);
            if (coincident is not null && coincident.Values.Any(existing =>
                    Math.Min(existing.Max, range.Max) - Math.Max(existing.Min, range.Min) > resolution * 8))
                return false;
            var curve = vary.Contains(range.Min) && vary.Contains(range.Max) ? seamCurve :
                deferTransverseSeam ? LiftPeriodicIsoCurve(seamCurve, vary, range) : null;
            if (curve is null)
                return false;
            var stops = new List<(double Station, BrepVertexId Vertex)>
                { (range.Min, vertices[2 * i]), (range.Max, vertices[2 * i + 1]) };
            foreach (var id in innerPoints)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (joinedPoints.Contains(id))
                    continue;
                var vertexId = GetLoop(id).Vertex!.Value;
                var vertex = GetVertex(vertexId);
                var zone = Math.Max(Tolerance, vertex.Tolerance);
                var hits = curve.SolvePoint(vertex.Point, new(CurvePointQuery.Intersect, zone, SingleResult: true), range);
                if (hits is [var hit] && !hit.IsRange && hit.Parameters.Min - range.Min > resolution &&
                    range.Max - hit.Parameters.Min > resolution)
                {
                    joinedPoints.Add(id);
                    stops.Add((hit.Parameters.Min, vertexId));
                }
            }
            stops.Sort(static (a, b) => a.Station.CompareTo(b.Station));
            var pieces = seamEdges[i] = new BrepEdgeId[stops.Count - 1];
            for (var j = 0; j < pieces.Length; j++)
            {
                var start = stops[j];
                var end = stops[j + 1];
                if (end.Station - start.Station <= resolution)
                    return false;
                pieces[j] = new(edges.Count);
                edges.Add(new(curve, new(start.Station, end.Station), start.Vertex, end.Vertex));
                seamUses.Add(new(2));
            }
        }

        var anchors = new int[crossings.Count];
        var crossed = new HashSet<int>();
        var stationOfVertex = new Dictionary<BrepVertexId, int>(crossings.Count);
        for (var i = 0; i < crossings.Count; i++)
        {
            var index = crossings[i].LoopIndex;
            crossed.Add(index);
            anchors[i] = FindUniqueTrimStartingAt(GetLoop(source.Loops[index]), vertices[i]);
            if (anchors[i] < 0)
                return false;
            stationOfVertex.Add(vertices[i], i);
        }

        var visited = new bool[crossings.Count];
        var remappedTrims = new Dictionary<(int Loop, int Trim), BrepEdgeUseReference>();
        var boundaries = new List<BrepLoop>();
        for (var i = 0; i < visited.Length; i++)
        {
            if (visited[i])
                continue;
            var boundary = ReadBoundary(i, GetSplitFaceId(face, boundaries.Count));
            if (boundary is null)
                return false;
            boundaries.Add(boundary);
        }
        if (boundaries.Count < 2 || seamUses.Any(uses => uses.Count != 2))
            return false;

        var joinedHoles = new HashSet<BrepLoopId>(joinedPoints);
        foreach (var index in crossed)
            if (index != 0)
                joinedHoles.Add(source.Loops[index]);
        if (!TryStoreSeamLoops(face, boundaries, joinedHoles, out var loops, out var oldToNew,
                out var outerLoops, out var mappedFaces))
            return false;

        var edgeArray = edges.ToArray();
        var patches = Array.ConvertAll(outerLoops, id => new List<BrepLoopId> { id });
        var innerOwners = new (BrepFaceId Face, int Index)[source.Loops.Length];
        if (crossed.Count < source.Loops.Length)
        {
            var draft = new Brep(_vertices, edgeArray, loops, mappedFaces, _shells, _regions, tolerance: Tolerance);
            var regions = Array.ConvertAll(outerLoops, id => new FaceUvRegion(draft, source.WithLoops([id]), liftedAxis));
            for (var i = 1; i < source.Loops.Length; i++)
            {
                if (crossed.Contains(i) || joinedPoints.Contains(source.Loops[i]))
                    continue;
                var id = oldToNew[source.Loops[i].Index];
                var inner = loops[id.Index];
                if (wrapLiftedTrims && inner.Vertex is null)
                {
                    var trims = new BrepTrim[inner.TrimCount];
                    for (var k = 0; k < trims.Length; k++)
                        trims[k] = WrapLiftedSeamTrim(inner.GetTrim(k), alongU, wrap, resolution);
                    loops[id.Index] = inner = new(trims);
                }
                var owner = -1;
                for (var k = 0; k < regions.Length; k++)
                {
                    if (!IsInnerLoopStrictlyInRegion(inner, surface, regions[k], cancellationToken, liftedAxis))
                        continue;
                    if (owner >= 0)
                        return false;
                    owner = k;
                }
                if (owner < 0)
                    return false;
                var destination = patches[owner];
                innerOwners[i] = (GetSplitFaceId(face, owner), destination.Count);
                destination.Add(id);
            }
        }

        (body, _, _) = FinishFaceSplitWithRadialCycles(face, edgeArray, loops, patches, Remap,
            seamUses.Select(uses => uses.ToArray()).ToArray(), mappedFaces, cancellationToken);
        newFaces = Enumerable.Range(1, patches.Length - 1).Select(patch => GetSplitFaceId(face, patch)).ToArray();
        return true;

        BrepLoop? ReadBoundary(int seed, BrepFaceId owner)
        {
            var boundary = new List<BrepTrim>();
            var start = seed;
            double? side = null;
            do
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (visited[start])
                    return null;
                visited[start] = true;
                var crossing = crossings[start];
                var loop = GetLoop(source.Loops[crossing.LoopIndex]);
                var pathStart = boundary.Count;
                var finish = -1;
                for (var step = 0; step < loop.TrimCount; step++)
                {
                    var index = (anchors[start] + step) % loop.TrimCount;
                    var trim = loop.GetTrim(index);
                    if (!remappedTrims.TryAdd((crossing.LoopIndex, index), new(owner, 0, boundary.Count, trim.IsReversed)))
                        return null;
                    boundary.Add(wrapLiftedTrims && !IsCoincident(trim, coincident)
                        ? WrapLiftedSeamTrim(trim, alongU, wrap, resolution) : trim);
                    var end = trim.SingularVertex;
                    if (trim.Edge is { } edgeId)
                    {
                        var edge = GetEdge(edgeId);
                        end = trim.IsReversed ? edge.StartVertex : edge.EndVertex;
                    }
                    if (end is { } vertex && stationOfVertex.TryGetValue(vertex, out var station))
                    {
                        finish = station;
                        break;
                    }
                }

                if (finish < 0)
                    return null;
                var first = boundary[pathStart];
                var uv = first.ParameterCurve;
                var point = first.IsReversed ? uv.Evaluate(uv.DomainEnd, SplineKnotSide.Left) : uv.Evaluate(uv.DomainStart);
                var coordinate = alongU ? point.X : point.Y;
                side ??= Math.Abs(coordinate - wrap.Min) <= resolution * 8 ? wrap.Min : wrap.Max;
                if (Math.Abs(coordinate - side.Value) > resolution * 8)
                    return null;
                if (wrapLiftedTrims &&
                    (!TryAnchorLiftedEndpoint(pathStart, crossings[start].Along, atEnd: false, side.Value) ||
                     !TryAnchorLiftedEndpoint(boundary.Count - 1, crossings[finish].Along, atEnd: true, side.Value)))
                    return null;

                var reversed = finish % 2 == 1;
                if (reversed != (side == wrap.Min ? alongU : !alongU))
                    return null;
                var pieces = seamEdges[finish / 2];
                var plane = new Plane3d(alongU ? new(side.Value, 0, 0) : new(0, side.Value, 0),
                    alongU ? new(1, 0, 0) : new(0, 1, 0));
                if (!HasValidSeamContacts(boundary, pathStart, plane, resolution, coincident))
                    return null;
                for (var i = 0; i < pieces.Length; i++)
                {
                    var id = pieces[reversed ? pieces.Length - 1 - i : i];
                    var range = edges[id.Index].Interval;
                    var a = alongU ? new Point3d(side.Value, range.Min, 0) : new(range.Min, side.Value, 0);
                    var b = alongU ? new Point3d(side.Value, range.Max, 0) : new(range.Max, side.Value, 0);
                    seamUses[id.Index - firstEdge].Add(new(owner, 0, boundary.Count, reversed));
                    boundary.Add(new(id, null, reversed, new BSplineCurve(1, [a, b], [range.Min, range.Min, range.Max, range.Max])));
                }
                start = reversed ? finish - 1 : finish + 1;
            } while (start != seed);

            var closed = new BrepLoop(boundary.ToArray());
            if (ReadLoopOrientation(closed, resolution, cancellationToken, requireConnected: true, out var bounds) !=
                BrepLoopOrientation.Counterclockwise)
                return null;
            var fixedBounds = alongU ? bounds.U : bounds.V;
            var varyingBounds = alongU ? bounds.V : bounds.U;
            var fitsVarying = deferTransverseSeam ? varyingBounds.Length <= vary.Length + resolution * 8 :
                vary.Contains(varyingBounds.Min, resolution * 8) && vary.Contains(varyingBounds.Max, resolution * 8);
            return fitsVarying && wrap.Contains(fixedBounds.Min, resolution * 8) &&
                wrap.Contains(fixedBounds.Max, resolution * 8) ? closed : null;

            bool TryAnchorLiftedEndpoint(int index, double along, bool atEnd, double coordinate)
            {
                var trim = boundary[index];
                var curve = trim.ParameterCurve;
                var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                var intrinsicEnd = atEnd != trim.IsReversed;
                var actual = intrinsicEnd ? curve.Evaluate(range.Max, SplineKnotSide.Left) : curve.Evaluate(range.Min);
                var anchor = alongU ? new Point3d(coordinate, along, 0) : new(along, coordinate, 0);
                if (actual == anchor)
                    return true;
                if (actual.OffsetFrom(anchor).Length > resolution * 8)
                    return false;
                // Use the same canonical endpoint on the lifted trim and the new seam's pcurve.
                var spline = BrepCurveGeometry.ToBoundedSpline(curve, range, resolution);
                boundary[index] = trim with { ParameterCurve = TranslateUvSpline(spline, default, anchor, reversed: intrinsicEnd) };
                return true;
            }
        }

        BrepEdgeUseReference Remap(BrepEdgeUseReference use)
        {
            if (use.Face != face)
                return use;
            if (crossed.Contains(use.LoopIndex))
                return remappedTrims[(use.LoopIndex, use.TrimIndex)];
            var owner = innerOwners[use.LoopIndex];
            return use with { Face = owner.Face, LoopIndex = owner.Index };
        }
    }

    private static bool HasValidSeamContacts(List<BrepTrim> boundary, int start, Plane3d plane, double resolution,
        Dictionary<BrepEdgeId, ParameterInterval>? coincident)
    {
        for (var i = start; i < boundary.Count; i++)
        {
            var use = boundary[i];
            var curve = use.ParameterCurve;
            var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), resolution);
            var atStart = use.IsReversed ? spline.DomainEnd : spline.DomainStart;
            var atEnd = use.IsReversed ? spline.DomainStart : spline.DomainEnd;
            var parameterResolution = 128 * (double.BitIncrement(1d) - 1) *
                Math.Max(spline.DomainEnd - spline.DomainStart, Math.Max(Math.Abs(atStart), Math.Abs(atEnd)));
            foreach (var hit in spline.IntersectPlane(plane, coplanarTolerance: resolution))
            {
                if (hit.IsRange && IsCoincident(use, coincident) && hit.Parameters.HasSameBounds(spline.DomainStart, spline.DomainEnd))
                    continue;
                if (!((i == start || IsCoincident(boundary[i - 1], coincident)) && IsEndpoint(hit, atStart) ||
                      (i == boundary.Count - 1 || IsCoincident(boundary[i + 1], coincident)) && IsEndpoint(hit, atEnd)))
                    return false;
            }

            bool IsEndpoint(CurvePlaneIntersection hit, double parameter)
            {
                if (Math.Max(Math.Abs(hit.Parameters.Min - parameter), Math.Abs(hit.Parameters.Max - parameter)) > parameterResolution)
                    return false;
                // A spatial split mapped back to the trim can shift the root by a few ulps.
                var endpoint = spline.Evaluate(parameter, parameter == spline.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
                return endpoint.OffsetFrom(hit.Point).Length <= resolution && Math.Abs(endpoint.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= resolution;
            }
        }
        return true;
    }

    private static bool IsCoincident(BrepTrim use, Dictionary<BrepEdgeId, ParameterInterval>? coincident) =>
        use.Edge is { } edge && coincident?.ContainsKey(edge) == true;

    private bool TryStoreSeamLoops(BrepFaceId face, List<BrepLoop> boundaries, HashSet<BrepLoopId> joinedHoles,
        out BrepLoop[] loops, out BrepLoopId[] oldToNew, out BrepLoopId[] outerLoops, out BrepFace[] faces)
    {
        loops = [];
        oldToNew = new BrepLoopId[_loops.Length];
        var rewritten = new List<BrepLoop>(_loops.Length + boundaries.Count - 1);
        var outer = GetFace(face).Loops[0];
        outerLoops = new BrepLoopId[boundaries.Count];
        var nextPatch = 1;
        for (var i = 0; i < _loops.Length; i++)
        {
            var id = new BrepLoopId(i);
            var next = new BrepLoopId(rewritten.Count);
            if (joinedHoles.Contains(id))
            {
                if (nextPatch < boundaries.Count)
                {
                    outerLoops[nextPatch] = next;
                    rewritten.Add(boundaries[nextPatch++]);
                }
                continue;
            }
            oldToNew[i] = next;
            if (id == outer)
                outerLoops[0] = next;
            rewritten.Add(id == outer ? boundaries[0] : _loops[i]);
        }
        for (; nextPatch < boundaries.Count; nextPatch++)
        {
            outerLoops[nextPatch] = new(rewritten.Count);
            rewritten.Add(boundaries[nextPatch]);
        }
        faces = (BrepFace[])_faces.Clone();
        for (var i = 0; i < faces.Length; i++)
        {
            if (i == face.Index)
                continue;
            var ids = faces[i].Loops.ToArray();
            for (var k = 0; k < ids.Length; k++)
            {
                if (ids[k] == outer || joinedHoles.Contains(ids[k]))
                    return false;
                ids[k] = oldToNew[ids[k].Index];
            }
            if (!faces[i].Loops.SequenceEqual(ids))
                faces[i] = faces[i].WithLoops(ids);
        }
        loops = rewritten.ToArray();
        return true;
    }
}
