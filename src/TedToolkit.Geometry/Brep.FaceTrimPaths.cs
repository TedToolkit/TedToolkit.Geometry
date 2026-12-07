// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts connected trim insertion in topology/brep/p2.rs and intersect/curve_class/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record FaceCutNode(Point2d Uv, Point3d Point, bool IsBoundary)
    {
        internal List<int> Segments { get; } = [];
    }

    private readonly record struct FaceCutSegment(FaceCutGuide Guide, BrepFaceCurveInterval Part, int Start, int End);

    private readonly record struct OrientedTrimSpan(FaceCutSegment Segment, bool Reversed)
    {
        internal BrepFaceCurveStation Start => Reversed ? Segment.Part.End : Segment.Part.Start;
        internal BrepFaceCurveStation End => Reversed ? Segment.Part.Start : Segment.Part.End;
    }

    private (Brep Body, BrepFaceId? NewFace)? InstallConnectedTrimPath(List<BrepFaceId> fragments, List<FaceCutGuide> deferred,
        double tolerance, CancellationToken cancellationToken)
    {
        foreach (var face in fragments)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var nodes = new List<FaceCutNode>();
            var segments = new List<FaceCutSegment>();
            var resolution = new FaceUvRegion(this, GetFace(face)).Resolution;
            foreach (var (guide, part) in ReadDeferredTrimSpans(face, deferred, resolution, tolerance, cancellationToken))
            {
                var start = FindNode(guide, part.Start);
                var end = FindNode(guide, part.End);
                if (start == end)
                    continue;
                nodes[start].Segments.Add(segments.Count);
                nodes[end].Segments.Add(segments.Count);
                segments.Add(new(guide, part, start, end));
            }

            for (var seed = 0; seed < nodes.Count; seed++)
                if (nodes[seed].IsBoundary && FindPath(seed, -1, -1) is { Length: > 1 } path &&
                    InstallTrimPath(face, path, tolerance, cancellationToken) is { } cut)
                    return cut;

            for (var edge = 0; edge < segments.Count; edge++)
            {
                var segment = segments[edge];
                if (nodes[segment.Start].IsBoundary || nodes[segment.End].IsBoundary ||
                    nodes[segment.Start].Segments.Count < 2 || nodes[segment.End].Segments.Count < 2 ||
                    FindPath(segment.End, segment.Start, edge) is not { } path)
                    continue;
                if (InstallTrimPath(face, [new(segment, false), .. path], tolerance, cancellationToken) is { } cut)
                    return cut;
            }

            int FindNode(FaceCutGuide guide, BrepFaceCurveStation station)
            {
                var uv = station.SurfaceParameters;
                var point = guide.Spatial.Evaluate(station.Parameter, station.Side);
                var boundary = station.Classification.Edge.HasValue || station.Classification.Vertex.HasValue;
                var index = nodes.FindIndex(candidate => candidate.IsBoundary == boundary &&
                    double.Hypot(uv.X - candidate.Uv.X, uv.Y - candidate.Uv.Y) <= resolution &&
                    point.OffsetFrom(candidate.Point).Length <= tolerance);
                if (index >= 0)
                    return index;
                nodes.Add(new(uv, point, boundary));
                return nodes.Count - 1;
            }

            OrientedTrimSpan[]? FindPath(int start, int target, int excluded)
            {
                var entered = new int[nodes.Count];
                Array.Fill(entered, -1);
                entered[start] = -2;
                var queue = new Queue<int>();
                queue.Enqueue(start);
                while (queue.TryDequeue(out var current))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    foreach (var edge in nodes[current].Segments)
                    {
                        if (edge == excluded)
                            continue;
                        var segment = segments[edge];
                        var next = segment.Start == current ? segment.End : segment.Start;
                        if (entered[next] != -1 || target >= 0 && nodes[next].IsBoundary)
                            continue;
                        entered[next] = edge;
                        if (next == target || target < 0 && nodes[next].IsBoundary)
                            return Retrace(next);
                        queue.Enqueue(next);
                    }
                }
                return null;

                OrientedTrimSpan[] Retrace(int end)
                {
                    var path = new List<OrientedTrimSpan>();
                    while (end != start)
                    {
                        var segment = segments[entered[end]];
                        var reversed = end == segment.Start;
                        path.Add(new(segment, reversed));
                        end = reversed ? segment.End : segment.Start;
                    }
                    path.Reverse();
                    return path.ToArray();
                }
            }
        }
        return null;
    }

    private (Brep Body, BrepFaceId? NewFace)? InstallTrimPath(BrepFaceId face, OrientedTrimSpan[] path, double tolerance,
        CancellationToken cancellationToken)
    {
        var spatialParts = new BSplineCurve[path.Length];
        var uvParts = new BSplineCurve[path.Length];
        var spatialJoin = new BSplineJoinSegment[path.Length];
        var uvJoin = new BSplineJoinSegment[path.Length];
        for (var i = 0; i < path.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var span = path[i];
            var interval = span.Segment.Part.Parameters;
            spatialParts[i] = span.Segment.Guide.Spatial.Extract(interval);
            uvParts[i] = span.Segment.Guide.Trace.ParameterCurve.Extract(interval);
            if (span.Reversed)
            {
                spatialParts[i] = spatialParts[i].Reverse();
                uvParts[i] = uvParts[i].Reverse();
            }
            var section = new ParameterInterval(i, i + 1);
            spatialJoin[i] = new(spatialParts[i].Reparameterize(section));
            uvJoin[i] = new(uvParts[i].Reparameterize(section));
        }
        if (BSplineCurve.Join(spatialJoin) is not { } spatial || BSplineCurve.Join(uvJoin) is not { } uv)
            return null;

        var point = uv.Evaluate(uv.DomainStart + (uv.DomainEnd - uv.DomainStart) / 2);
        var cut = new BrepFaceCurveInterval(path[0].Start with { Parameter = uv.DomainStart, Side = SplineKnotSide.Right },
            new((uv.DomainStart + uv.DomainEnd) / 2, SplineKnotSide.Right, new(point.X, point.Y), new(BrepFacePointLocation.Interior)),
            path[^1].End with { Parameter = uv.DomainEnd, Side = SplineKnotSide.Left });
        var trace = new CurveOnSurface(GetFace(face).Surface, uv);
        if (InstallTrimSection(face, spatial, trace, cut, tolerance, cancellationToken) is not { } inserted)
            return null;

        var body = inserted.Body.RestoreTrimSpans(inserted.Edge, spatialParts, uvParts, tolerance, cancellationToken);
        foreach (var span in path)
            span.Segment.Guide.Installed.Add(span.Segment.Part.Parameters);
        return (body, inserted.NewFace);
    }

    private Brep RestoreTrimSpans(BrepEdgeId joined, BSplineCurve[] spatial, BSplineCurve[] parameters, double tolerance,
        CancellationToken cancellationToken)
    {
        // The joined path determines the loop partition. The resulting edges retain their own source spans and domains.
        var created = GetEdge(joined);
        var vertices = new List<BrepVertex>(_vertices);
        var sites = new List<(double Parameter, BrepVertexId Vertex)>();
        for (var i = 1; i < spatial.Length; i++)
        {
            var point = created.Curve.Evaluate(i);
            sites.Add((i, new(vertices.Count)));
            vertices.Add(new(point) { Tolerance = tolerance });
        }
        var (body, pieces) = ApplyBoundarySplits(vertices.ToArray(), new() { [joined] = sites }, cancellationToken,
            preserveMatchedTrimParameters: true);
        var edges = (BrepEdge[])body._edges.Clone();
        var loops = (BrepLoop[])body._loops.Clone();
        var remapped = new Dictionary<BrepEdgeId, int>();
        var children = pieces[joined];
        for (var i = 0; i < children.Length; i++)
        {
            var edge = children[i];
            edges[edge.Index] = edges[edge.Index] with { Curve = spatial[i], Interval = new(spatial[i].DomainStart, spatial[i].DomainEnd) };
            remapped.Add(edge, i);
        }
        for (var j = 0; j < loops.Length; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = loops[j];
            BrepTrim[]? trims = null;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } edge || !remapped.TryGetValue(edge, out var index))
                    continue;
                trims ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                trims[i] = trim with { ParameterCurve = parameters[index] };
            }
            if (trims is not null)
                loops[j] = new(trims, loop.Vertex);
        }
        return new(body._vertices, edges, loops, body._faces, body._shells, body._regions, body._authoredRadialUses, tolerance: Tolerance);
    }
}
