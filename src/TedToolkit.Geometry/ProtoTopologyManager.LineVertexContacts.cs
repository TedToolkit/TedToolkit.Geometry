// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts split_edges_at_vertices in boolean/topology_intersector/p2.rs.

namespace TedToolkit.Geometry;

internal sealed record ProtoLineVertexSplits(Brep Body, Dictionary<BrepEdgeId, BrepEdgeId[]> EdgePieces,
    List<(BrepVertexId Source, BrepVertexId Split)> RelatedVertices);

internal sealed partial class ProtoTopologyManager
{
    private Dictionary<Brep, Dictionary<BrepEdgeId, BrepEdgeId[]>>? _lineVertexSplitOrigins;
    private Dictionary<(Brep Body, BrepVertexId Vertex), double>? _lineVertexPairZones;

    private void RecordLineVertexPair(Brep first, BrepVertexId a, Brep second, BrepVertexId b, double zone)
    {
        var pairs = _lineVertexPairZones ??= new();
        var left = (first, a);
        var right = (second, b);
        pairs[left] = Math.Max(pairs.GetValueOrDefault(left), zone);
        pairs[right] = Math.Max(pairs.GetValueOrDefault(right), zone);
    }

    internal PlanarBooleanImprint RestoreLineVertexEdgeOrigins(Brep source, PlanarBooleanImprint imprint)
    {
        if (imprint.EdgeSources is not { } origins || _lineVertexSplitOrigins is null ||
            !_lineVertexSplitOrigins.TryGetValue(source, out var splits))
            return imprint;
        var parents = new Dictionary<int, int>();
        foreach (var (parent, pieces) in splits)
            foreach (var piece in pieces)
                parents.Add(piece.Index, parent.Index);
        return imprint with { EdgeSources = Array.ConvertAll(origins, index => parents.GetValueOrDefault(index, index)) };
    }

    internal static ProtoLineVertexSplits SplitLineEdgesAtVertices(Brep vertices, Brep target, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var lines = new List<SplitLine>();
        var widest = 0d;
        var bounds = Bounds3d.Empty;
        for (var i = 0; i < target.Edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = target.GetEdge(new(i));
            if (!TryReadLineSpan(edge, out var start, out var end) || edge.StartVertex is not { } from ||
                edge.EndVertex is not { } to || from == to)
                continue;
            var box = new Bounds3d(start, end);
            lines.Add(new(new(i), edge, box));
            bounds = bounds.Union(box);
            widest = Math.Max(widest, edge.Tolerance);
        }
        if (lines.Count == 0)
            return new(target, [], []);

        if (widest == 0 && !vertices.Vertices.ToArray().Any(vertex => vertex.Tolerance > 0))
            return new(target, [], []);

        var search = double.IsFinite(bounds.MaximumLength) ? new SpatialTree<SplitLine>(bounds) : null;
        foreach (var line in lines)
            search?.Add(line.Bounds, line);
        var related = new List<(BrepVertexId Source, BrepVertexId Split)>();
        var points = new List<BrepVertex>(target.Vertices.ToArray());
        for (var i = 0; i < vertices.Vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = vertices.GetVertex(new(i));
            var reach = vertex.Tolerance + widest;
            if (!(reach > 0 && double.IsFinite(reach)))
                continue;
            var query = new Bounds3d(vertex.Point).Expand(reach);
            var nearby = search is not null && query.Min.IsFinite && query.Max.IsFinite
                ? search.Query(query).Select(entry => entry.Item!).OrderBy(line => line.Id.Index)
                : (IEnumerable<SplitLine>)lines.Where(line => line.Bounds.Contains(vertex.Point, reach));
            foreach (var line in nearby)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var tolerance = vertex.Tolerance + line.Edge.Tolerance;
                if (ReadSplit(line, vertex.Point, tolerance, out var parameter, out var point) is { } onEnd)
                {
                    if (!onEnd)
                    {
                        var split = new BrepVertexId(points.Count);
                        points.Add(new(point) { Tolerance = line.Edge.Tolerance });
                        line.Sites.Add((parameter, split));
                        related.Add((new(i), split));
                    }
                    break;
                }
            }
        }
        var cuts = lines.Where(line => line.Sites.Count != 0)
            .ToDictionary(line => line.Id, line => line.Sites.OrderBy(site => site.Parameter).ToList());
        var (body, pieces) = target.ApplyBoundarySplits(points.ToArray(), cuts, cancellationToken, preserveMatchedTrimParameters: true);
        return new(body, pieces, related);
    }

    // Null leaves this line unrelated. True identifies an endpoint that already owns the contact.
    private static bool? ReadSplit(SplitLine line, Point3d source, double tolerance, out double parameter, out Point3d point)
    {
        parameter = default;
        point = default;
        var lower = line.Edge.Interval.Min;
        foreach (var upper in line.Sites.Select(site => site.Parameter).Order().Append(line.Edge.Interval.Max))
        {
            var start = line.Edge.Curve.Evaluate(lower, SplineKnotSide.Right);
            var end = line.Edge.Curve.Evaluate(upper, SplineKnotSide.Left);
            if (new Bounds3d(start, end).Contains(source, tolerance))
            {
                var rounding = CertifiedGeometry.Gamma(16) *
                    (source.OffsetFrom(default).Length + start.OffsetFrom(default).Length + end.OffsetFrom(default).Length);
                if (!(start.OffsetFrom(source).Length - rounding >= tolerance &&
                    end.OffsetFrom(source).Length - rounding >= tolerance))
                    return true;
                var chord = end.OffsetFrom(start);
                if (chord.TryNormalizeDirection(out var direction))
                {
                    var fraction = source.OffsetFrom(start).Dot(direction) / chord.Length;
                    if (fraction is > 0 and < 1)
                    {
                        var at = double.Lerp(lower, upper, fraction);
                        var foot = line.Edge.Curve.Evaluate(at, SplineKnotSide.Right);
                        var gap = foot.OffsetFrom(source).Length;
                        if (lower < at && at < upper && gap > rounding && gap + rounding < tolerance)
                        {
                            parameter = at;
                            point = foot;
                            return false;
                        }
                    }
                }
            }
            lower = upper;
        }
        return null;
    }

    private sealed record SplitLine(BrepEdgeId Id, BrepEdge Edge, Bounds3d Bounds)
    {
        internal List<(double Parameter, BrepVertexId Vertex)> Sites { get; } = [];
    }
}
