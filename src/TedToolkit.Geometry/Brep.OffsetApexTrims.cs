// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the conical truncation in surface/cone/p2.rs and lamina edge trimming
// in offset/offset_geometry_creation.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep ClipOffsetTrimsAtPole(BSplineSurface offset, IBrepFaceLabel label, SurfaceBoundarySides side,
        DetachedOffsetLineage? lineage)
    {
        var face = _faces[0];
        var active = offset.ActiveSurfaceBounds;
        var modeled = face.ModeledDomain;
        if (modeled is { } original)
        {
            if (!original.TryIntersect(active, out var retained) || !(retained.Width > 0 && retained.Height > 0))
                throw new InvalidOperationException("The offset leaves no modeled face area.");
            modeled = retained;
        }
        var support = modeled is { } window && window != active ? offset.Extract(window) : offset;
        var fixedU = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        var minimum = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
        var coordinate = fixedU ? (minimum ? active.Min.X : active.Max.X) : (minimum ? active.Min.Y : active.Max.Y);
        var sign = minimum ? 1d : -1d;
        var cut = new Plane3d(fixedU ? new(coordinate, 0, 0) : new(0, coordinate, 0),
            fixedU ? new(sign, 0, 0) : new(0, sign, 0));
        var resolution = FaceUvRegion.ReadResolution(face.Surface.ActiveSurfaceBounds);
        var nodes = new List<ApexTrimNode>();
        var arcs = new List<ApexTrimArc>();
        var sourceUse = 0;

        foreach (var loopId in face.Loops)
        {
            var loop = _loops[loopId.Index];
            if (loop.Vertex.HasValue)
                throw new NotSupportedException("Clipping an offset with an isolated point loop is unsupported.");
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                var uv = trim.ParameterCurve;
                var edge = trim.Edge is { } originalId ? _edges[originalId.Index] : (BrepEdge?)null;
                var range = edge?.Interval ?? new ParameterInterval(uv.DomainStart, uv.DomainEnd);
                var parameters = ReadOffsetUv(uv, range);
                foreach (var part in parameters.CutWithPlane(cut, coplanarTolerance: resolution))
                {
                    if (edge is null)
                        throw new NotSupportedException("A source singular trim survives as a regular boundary.");
                    var curve = SnapToCut(part);
                    var start = FindNode(curve.Evaluate(curve.DomainStart), curve.DomainStart == range.Min ? edge.Value.StartVertex : null);
                    var end = FindNode(curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left), curve.DomainEnd == range.Max ? edge.Value.EndVertex : null);
                    AddArc(trim.Edge, curve, trim.IsReversed ? end : start, trim.IsReversed ? start : end, trim.IsReversed,
                        parameters, sourceUse);
                }
                sourceUse++;
            }
        }
        if (arcs.Count == 0)
            throw new InvalidOperationException("The offset leaves no positive-area trim.");

        // In the positive traversal the retained face lies to the left of its cut boundary.
        var ascending = fixedU != minimum;
        var openEnds = Enumerable.Range(0, nodes.Count).Where(i => nodes[i].Incoming < 0 || nodes[i].Outgoing < 0)
            .OrderBy(i => (ascending ? 1 : -1) * (fixedU ? nodes[i].Parameters.Y : nodes[i].Parameters.X)).ToArray();
        if (openEnds.Length % 2 != 0)
            throw new ArithmeticException("The offset cut has an unmatched boundary endpoint.");
        for (var i = 0; i < openEnds.Length; i += 2)
        {
            var start = openEnds[i];
            var end = openEnds[i + 1];
            var from = nodes[start];
            var to = nodes[end];
            if (!from.AtPole || !to.AtPole || from.Outgoing >= 0 || to.Incoming >= 0)
                throw new ArithmeticException("The offset cut does not bound the retained face consistently.");
            var connector = new LineSegment3d(from.Parameters, to.Parameters).ToBSplineCurve();
            AddArc(null, connector, start, end, reversed: false);
        }

        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var sourceVertices = new Dictionary<BrepVertexId, BrepVertexId>();
        var sourceEdges = new Dictionary<(BrepEdgeId, ParameterInterval), BrepEdgeId>();
        var boundaryUses = lineage?.TrackApplicationCopies == true ? new List<ApexOffsetBoundaryUse>() : null;
        var visited = new bool[arcs.Count];
        BrepVertexId? pole = null;
        for (var i = 0; i < arcs.Count; i++)
        {
            if (visited[i])
                continue;
            var trims = new List<BrepTrim>();
            var current = i;
            do
            {
                if (visited[current])
                    throw new ArithmeticException("The offset cut does not form a closed UV loop.");
                visited[current] = true;
                var arc = arcs[current];
                var from = MapVertex(nodes[arc.Start]);
                var to = MapVertex(nodes[arc.End]);
                if (arc.Source is { } edgeId)
                {
                    var parameters = arc.Curve;
                    var interval = new ParameterInterval(parameters.DomainStart, parameters.DomainEnd);
                    var start = arc.Reversed ? to : from;
                    var end = arc.Reversed ? from : to;
                    var edge = _edges[edgeId.Index];
                    var allowance = Math.Max(1e-12, Math.Max(Tolerance, edge.Tolerance));
                    if (!sourceEdges.TryGetValue((edgeId, interval), out var target))
                    {
                        var spatial = ComposeOffsetEdge(support, parameters, interval);
                        target = new(edges.Count);
                        sourceEdges.Add((edgeId, interval), target);
                        edges.Add(CertifyOffsetEdge(edge with { Interval = interval, StartVertex = start, EndVertex = end },
                            spatial, parameters, support, allowance));
                    }
                    else
                    {
                        edge = edges[target.Index];
                        if (edge.StartVertex != start || edge.EndVertex != end)
                            throw new ArithmeticException("The offset separates the endpoints of a shared seam.");
                        edges[target.Index] = CertifyOffsetEdge(edge, (BSplineCurve)edge.Curve, parameters, support, allowance);
                    }
                    trims.Add(new(target, null, arc.Reversed, parameters));
                    boundaryUses?.Add(new(new(loops.Count), target, arc));
                }
                else
                    trims.Add(new(null, from, false, arc.Curve));
                current = nodes[arc.End].Outgoing;
            } while (current != i);
            loops.Add(new([.. trims]));
        }
        var result = AssembleOffsetApexFaces(offset, modeled, label, face, [.. vertices], [.. edges], [.. loops], resolution);
        if (lineage is not null)
        {
            if (boundaryUses is not null)
                CopyApexBoundaryValues(result, boundaryUses, fixedU, coordinate, resolution, lineage);
            var remapped = new int[edges.Count];
            foreach (var ((source, _), target) in sourceEdges)
                remapped[target.Index] = lineage.Edges[source.Index];
            lineage.Edges.Clear();
            lineage.Edges.AddRange(remapped);
            lineage.Faces.AddRange(Enumerable.Repeat(lineage.Faces[0], result._faces.Length - 1));
        }
        return result;

        bool OnCut(Point3d point) => Math.Abs((fixedU ? point.X : point.Y) - coordinate) <= resolution;

        Point3d Snap(Point3d point) => fixedU ? new(coordinate, point.Y, 0) : new(point.X, coordinate, 0);

        BSplineCurve SnapToCut(BSplineCurve curve)
        {
            var first = curve.ControlPoints[0];
            var last = curve.ControlPoints[^1];
            var a = OnCut(first) ? Snap(first) : first;
            var b = OnCut(last) ? Snap(last) : last;
            if (a == first && b == last)
                return curve;
            var controls = curve.ControlPoints.ToArray();
            controls[0] = a;
            controls[^1] = b;
            return BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
        }

        int FindNode(Point3d parameters, BrepVertexId? original)
        {
            var atPole = OnCut(parameters);
            if (atPole)
                parameters = Snap(parameters);
            var index = nodes.FindIndex(node => parameters.OffsetFrom(node.Parameters).Length <= resolution);
            if (index < 0)
            {
                index = nodes.Count;
                nodes.Add(new(parameters, atPole, original));
            }
            else if (nodes[index].SourceVertex is null)
                nodes[index].SourceVertex = original;
            return index;
        }

        void AddArc(BrepEdgeId? source, BSplineCurve curve, int start, int end, bool reversed,
            BSplineCurve? original = null, int originalUse = -1)
        {
            if (nodes[start].Outgoing >= 0 || nodes[end].Incoming >= 0)
                throw new NotSupportedException("More than one trim leaves or enters the same UV boundary point.");
            nodes[start].Outgoing = nodes[end].Incoming = arcs.Count;
            arcs.Add(new(source, curve, start, end, reversed, original, originalUse));
        }

        BrepVertexId MapVertex(ApexTrimNode node)
        {
            if (node.AtPole && pole is { } tip)
                return tip;
            if (node.Vertex is { } existing)
                return existing;
            var original = node.SourceVertex;
            if (original is { } source && sourceVertices.TryGetValue(source, out var id))
                return id;
            var point = support.Evaluate(node.Parameters.X, node.Parameters.Y);
            var vertex = original is { } old ? _vertices[old.Index] with { Point = point } : new BrepVertex(point);
            id = new(vertices.Count);
            vertices.Add(vertex);
            node.Vertex = id;
            if (node.AtPole)
                pole = id;
            if (original is { } oldId)
                sourceVertices.Add(oldId, id);
            return id;
        }
    }

    private void CopyApexBoundaryValues(Brep result, IReadOnlyList<ApexOffsetBoundaryUse> boundary, bool fixedU, double cut,
        double resolution, DetachedOffsetLineage lineage)
    {
        var origins = new int[result._edges.Length];
        Array.Fill(origins, -1);
        var vertices = new List<(int Source, int Target, double CutDistance, double Angular)>();
        var byLoop = boundary.ToLookup(use => use.Loop);
        foreach (var face in result._faces)
        {
            var uses = face.Loops.ToArray().SelectMany(loop => byLoop[loop]);
            foreach (var group in uses.GroupBy(use => use.Arc.OriginalUse))
            {
                // Each original boundary use can supply one copy on each rebuilt face.
                // Compare retained spans in the original edge's parameterization.
                var source = group.First().Arc.Source!.Value;
                var before = GetEdge(source);
                var middle = before.Interval.Evaluate(.5);
                var selected = group.MinBy(use => Math.Abs(result.GetEdge(use.Edge).Interval.Evaluate(.5) - middle));
                origins[selected.Edge.Index] = lineage.Edges[source.Index];
                if (lineage.Vertices is null)
                    continue;
                var after = result.GetEdge(selected.Edge);
                var uv = selected.Arc.Original!;
                AddEndpoint(before.StartVertex, after.StartVertex, uv.Evaluate(uv.DomainStart));
                AddEndpoint(before.EndVertex, after.EndVertex, uv.Evaluate(uv.DomainEnd, SplineKnotSide.Left));
            }
        }
        lineage.ApplicationEdges = origins;
        if (lineage.Vertices is not { } sourceVertices)
            return;

        var mapped = new int[result.Vertices.Length];
        Array.Fill(mapped, -1);
        // Multiple original endpoints can copy onto the same pole. Use the closest
        // endpoint in the axial parameter, then the upper angular boundary at a tie.
        foreach (var pair in vertices.OrderBy(pair => pair.CutDistance).ThenByDescending(pair => pair.Angular))
        {
            if (mapped[pair.Target] < 0)
                mapped[pair.Target] = pair.Source;
            else if (mapped[pair.Target] != pair.Source)
                lineage.VertexCopies.Add((pair.Source, pair.Target));
        }
        sourceVertices.Clear();
        sourceVertices.AddRange(mapped);

        void AddEndpoint(BrepVertexId? source, BrepVertexId? target, Point3d uv)
        {
            if (source is not { } before || target is not { } after)
                return;
            var axial = fixedU ? uv.X : uv.Y;
            var angular = fixedU ? uv.Y : uv.X;
            vertices.Add((lineage.Vertices![before.Index], after.Index, Math.Round(Math.Abs(axial - cut) / resolution), angular));
        }
    }

    private Brep AssembleOffsetApexFaces(BSplineSurface offset, Bounds2d? modeled, IBrepFaceLabel label, BrepFace original,
        BrepVertex[] vertices, BrepEdge[] edges, BrepLoop[] loops, double resolution)
    {
        var draft = new Brep(vertices, edges, loops, [], [], [], Tolerance);
        var outers = new List<(List<BrepLoopId> Loops, FaceUvRegion Region)>();
        var holes = new List<BrepLoopId>();
        for (var i = 0; i < loops.Length; i++)
        {
            var id = new BrepLoopId(i);
            var orientation = ReadLoopOrientation(loops[i], resolution, default, requireConnected: true, out _);
            if (orientation == BrepLoopOrientation.Counterclockwise)
                outers.Add((new List<BrepLoopId> { id }, new FaceUvRegion(draft, CreateFace([id]))));
            else if (orientation == BrepLoopOrientation.Clockwise)
                holes.Add(id);
            else
                throw new ArithmeticException("The offset cut produced a loop with indeterminate orientation.");
        }
        if (outers.Count == 0)
            throw new InvalidOperationException("The offset leaves no outer boundary.");
        foreach (var hole in holes)
        {
            var trim = loops[hole.Index].GetTrim(0).ParameterCurve;
            var point = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, .5));
            var owners = outers.Where(outer => outer.Region.IsInterior(new(point.X, point.Y))).ToArray();
            if (owners.Length != 1)
                throw new ArithmeticException("The retained hole has no unique outer loop.");
            owners[0].Loops.Add(hole);
        }
        var faces = outers.Select(outer => CreateFace(outer.Loops.ToArray())).ToArray();
        var sides = Enumerable.Range(0, faces.Length).SelectMany(i => new BrepFaceUse[] { new(new(i), false), new(new(i), true) })
            .ToArray();
        return new(vertices, edges, loops, faces, [new(new(0), sides)], [new(true, [new(0)])], Tolerance);

        BrepFace CreateFace(BrepLoopId[] ids) =>
            new(offset, ids, original.FirstSideIsReversed, original.MassAttribute, modeled, label);
    }

    private sealed class ApexTrimNode(Point3d parameters, bool atPole, BrepVertexId? sourceVertex)
    {
        internal Point3d Parameters { get; } = parameters;
        internal bool AtPole { get; } = atPole;
        internal BrepVertexId? SourceVertex { get; set; } = sourceVertex;
        internal BrepVertexId? Vertex { get; set; }
        internal int Incoming { get; set; } = -1;
        internal int Outgoing { get; set; } = -1;
    }

    private readonly record struct ApexTrimArc(BrepEdgeId? Source, BSplineCurve Curve, int Start, int End, bool Reversed,
        BSplineCurve? Original, int OriginalUse);
    private readonly record struct ApexOffsetBoundaryUse(BrepLoopId Loop, BrepEdgeId Edge, ApexTrimArc Arc);
}
