// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the edge-on-face completion in boolean/topology_intersector/p2.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private void CompleteLineEdgeFaceContacts(Brep first, Brep second, SortedSet<int> sections, double tolerance,
        CancellationToken cancellationToken)
    {
        var left = new Dictionary<BrepVertexId, LineEndpointMate>();
        var right = new Dictionary<BrepVertexId, LineEndpointMate>();
        var ambiguousLeft = new HashSet<BrepVertexId>();
        var ambiguousRight = new HashSet<BrepVertexId>();
        foreach (var i in sections)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(new(i));
            if (edge.Definition?.Sources is not { } links || !IsCoincidentLineCrossing(links.First, links.Second))
                continue;
            Record(edge.Start, edge.StartDefinition);
            Record(edge.End, edge.EndDefinition);
        }
        if (left.Count < 2)
            return;
        Complete(first, second, left, ambiguousLeft, isSecond: false);
        Complete(second, first, right, ambiguousRight, isSecond: true);

        void Record(ProtoVertexId? id, int? index)
        {
            if (id is not { } vertex || index is not { } definition)
                return;
            var item = GetDefinitions(vertex)[definition];
            if (item.First?.Witness.Vertex is not { } a || item.Second?.Witness.Vertex is not { } b)
                return;
            Add(left, ambiguousLeft, a, b);
            Add(right, ambiguousRight, b, a);

            void Add(Dictionary<BrepVertexId, LineEndpointMate> map, HashSet<BrepVertexId> ambiguous,
                BrepVertexId from, BrepVertexId to)
            {
                if (map.TryAdd(from, new(to, vertex, definition)))
                    return;
                var existing = map[from];
                if (existing.Vertex != to || existing.Proto != vertex)
                    ambiguous.Add(from);
            }
        }

        void Complete(Brep source, Brep target, Dictionary<BrepVertexId, LineEndpointMate> known,
            HashSet<BrepVertexId> ambiguous, bool isSecond)
        {
            for (var i = 0; i < source.Edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(i);
                var edge = source.GetEdge(id);
                if (edge.StartVertex is not { } v0 || edge.EndVertex is not { } v1 ||
                    ambiguous.Contains(v0) || ambiguous.Contains(v1) ||
                    !known.TryGetValue(v0, out var from) || !known.TryGetValue(v1, out var to) || from.Vertex == to.Vertex ||
                    !TryReadLineSpan(edge, out var a, out var b) || HasSection(from.Proto, to.Proto))
                    continue;
                var guide = new LineSegment3d(a, b);
                var interval = new ParameterInterval(0, 1);
                if (FindLineContactFace(target, guide, from.Vertex, to.Vertex, edge.Tolerance + target.Tolerance,
                        cancellationToken) is not { } match)
                    continue;
                var defined = Math.Max(tolerance, match.Gap);
                var t = edge.Interval.Midpoint;
                var onEdge = new ProtoBoundaryContact(source, new(edge.Curve.Evaluate(t), 0, edge: id, edgeParameter: t),
                    SourceTolerance: edge.Tolerance);
                var middle = match.Trim.Evaluate(.5);
                var onFace = new ProtoBoundaryContact(target, new(target.GetFace(match.Face).Surface.Evaluate(middle.X, middle.Y),
                    match.Gap, face: match.Face, surfaceParameters: middle), SourceTolerance: defined);
                var sources = isSecond ? new ProtoEdgeSources(onFace, onEdge) : new(onEdge, onFace);
                var section = new ProtoEdge(guide, interval, from.Proto, to.Proto)
                {
                    StartDefinition = from.Definition,
                    EndDefinition = to.Definition,
                    Tolerance = defined,
                    Definition = new(defined, sources, isSecond ? match.Trim : null, isSecond ? null : match.Trim),
                };
                sections.Add(FindOrAddEdge(section, cancellationToken).Edge.Index);
            }
        }

        bool HasSection(ProtoVertexId from, ProtoVertexId to)
        {
            foreach (var id in GetIncidentEdges(from))
            {
                var edge = GetEdge(id);
                if (edge.Start == to || edge.End == to)
                    return true;
            }
            return false;
        }
    }

    internal static (BrepFaceId Face, ICurve2d Trim, double Gap)? FindLineContactFace(Brep target, LineSegment3d guide,
        BrepVertexId from, BrepVertexId to, double limit, CancellationToken cancellationToken)
    {
        if (!(limit > 0 && double.IsFinite(limit)))
            return null;
        (BrepFaceId Face, ICurve2d Trim, double Gap)? result = null;
        var spatial = guide.ToBSplineCurve();
        for (var i = 0; i < target.Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (target.GetFace(id) is not { Plane: not null, ProceduralBlend: null, ProceduralSweep: null } face ||
                ReadLineContactEndpoints(target, face, from, to) is not { } endpoints)
                continue;
            var uv = ParameterSegment(endpoints.Start, endpoints.End);
            var trace = new CurveOnSurface(face.Surface, uv);
            var intervals = target.ClassifyFaceCurve(id, trace, limit, cancellationToken).Intervals;
            if (intervals.Length != 1 || intervals[0] is not { Start.Classification.Vertex: { } a,
                    End.Classification.Vertex: { } b, Midpoint.Classification.Location: BrepFacePointLocation.Interior } ||
                a != from || b != to ||
                !spatial.TryBoundLiftGap(uv, face.Surface, out var gap, sufficientBound: limit, cancellationToken: cancellationToken) ||
                !(gap <= limit))
                continue;
            if (result.HasValue)
                return null;
            result = (id, ReadParameterCurve(uv), gap);
        }
        return result;
    }

    private static (Point2d Start, Point2d End)? ReadLineContactEndpoints(Brep body, BrepFace face,
        BrepVertexId start, BrepVertexId end)
    {
        Point2d? first = null, last = null;
        foreach (var id in face.Loops)
        {
            var loop = body.GetLoop(id);
            foreach (var use in loop.Edges)
            {
                var edge = body.GetEdge(use.Edge);
                var from = use.IsReversed ? edge.EndVertex : edge.StartVertex;
                var to = use.IsReversed ? edge.StartVertex : edge.EndVertex;
                if (from == start && to == end || from == end && to == start)
                    return null;
                if (from != start && from != end)
                    continue;
                var trim = use.ParameterCurve;
                var point = use.IsReversed ? trim.Evaluate(trim.DomainEnd, SplineKnotSide.Left) : trim.Evaluate(trim.DomainStart);
                var uv = new Point2d(point.X, point.Y);
                if (!face.Surface.ActiveSurfaceBounds.Contains(uv) ||
                    from == start && first.HasValue || from == end && last.HasValue)
                    return null;
                if (from == start)
                    first = uv;
                else
                    last = uv;
            }
        }
        return first is { } a && last is { } b ? (a, b) : null;
    }

    private readonly record struct LineEndpointMate(BrepVertexId Vertex, ProtoVertexId Proto, int Definition);
}
