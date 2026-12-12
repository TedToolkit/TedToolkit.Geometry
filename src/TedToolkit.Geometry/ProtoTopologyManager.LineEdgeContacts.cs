// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coincident_line_edges in boolean/topology_intersector/p2.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private (Brep First, Brep Second, HashSet<(BrepEdgeId First, BrepEdgeId Second)> Edges)? _coincidentLines;

    internal bool HasCoincidentLineEdges => _coincidentLines.HasValue;

    private void SetCoincidentLineEdges(Brep first, Brep second, HashSet<(BrepEdgeId First, BrepEdgeId Second)> pairs)
    {
        if (pairs.Count != 0)
            _coincidentLines = (first, second, pairs);
    }

    private bool IsCoincidentLineCrossing(ProtoBoundaryContact first, ProtoBoundaryContact second)
    {
        if (_coincidentLines is not { } pair || first.Witness.Vertex.HasValue || second.Witness.Vertex.HasValue ||
            first.Witness.Edge is not { } a || second.Witness.Edge is not { } b)
            return false;
        if (ReferenceEquals(first.Body, pair.First) && ReferenceEquals(second.Body, pair.Second))
            return pair.Edges.Contains((a, b));
        return ReferenceEquals(first.Body, pair.Second) && ReferenceEquals(second.Body, pair.First) && pair.Edges.Contains((b, a));
    }

    internal static HashSet<(BrepEdgeId First, BrepEdgeId Second)> FindCoincidentLineEdges(Brep first, Brep second,
        CancellationToken cancellationToken = default, ProtoLineVertexSplits? firstSplits = null,
        ProtoLineVertexSplits? secondSplits = null, bool refuseUnresolvedShortPairs = false)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var pairs = new HashSet<(BrepEdgeId, BrepEdgeId)>();
        var candidates = ReadLines(second, cancellationToken);
        if (candidates.Count == 0)
            return pairs;
        var lines = ReadLines(first, cancellationToken);
        if (lines.Count == 0)
            return pairs;
        var widest = candidates.Max(line => line.Zone);
        if (widest == 0 && !lines.Any(line => line.Zone > 0))
            return pairs;

        var fromFirst = secondSplits?.RelatedVertices.ToHashSet();
        var firstSplitTargets = fromFirst?.Select(pair => pair.Split).ToHashSet();
        var fromSecond = firstSplits?.RelatedVertices.ToHashSet();

        var bounds = Bounds3d.Empty;
        foreach (var line in candidates)
            bounds = bounds.Union(line.Bounds);
        var search = double.IsFinite(bounds.MaximumLength) ? new SpatialTree<LineSpan>(bounds) : null;
        if (search is not null)
            foreach (var candidate in candidates)
                search.Add(candidate.Bounds, candidate);
        foreach (var a in lines)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var reach = a.Zone + widest;
            var query = a.Bounds.Expand(reach);
            var nearby = search is not null && query.Min.IsFinite && query.Max.IsFinite && double.IsFinite(query.MaximumLength)
                ? search.Query(query).Select(entry => entry.Item!)
                : candidates.Where(b => !a.Bounds.IsDisjointFrom(b.Bounds, reach));
            foreach (var b in nearby)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var zone = a.Zone + b.Zone;
                // The separation is convex along affine interpolation from the paired ends.
                var longEnough = a.Length > 2 * zone && b.Length > 2 * zone;
                if (Fits(b.Start, b.End, b.StartVertex, b.EndVertex) || Fits(b.End, b.Start, b.EndVertex, b.StartVertex))
                    pairs.Add((a.Id, b.Id));

                bool Fits(Point3d start, Point3d end, BrepVertexId? startVertex, BrepVertexId? endVertex)
                {
                    if (!(RoundedDistance(a.Start, start) < zone && RoundedDistance(a.End, end) < zone))
                        return false;
                    if (longEnough)
                        return true;

                    // Each short edge contains a split made by an original endpoint of the other
                    // edge. Both crossed pairings must stay outside the zone, including roundoff.
                    if (!(a.StartVertex is { } aStart && a.EndVertex is { } aEnd &&
                        startVertex is { } bStart && endVertex is { } bEnd &&
                        fromFirst is not null && fromSecond is not null && firstSplitTargets is not null &&
                        (fromFirst.Contains((aStart, bStart)) && fromSecond.Contains((bEnd, aEnd)) && !firstSplitTargets.Contains(bEnd) ||
                         fromFirst.Contains((aEnd, bEnd)) && fromSecond.Contains((bStart, aStart)) && !firstSplitTargets.Contains(bStart))))
                        return false;
                    var separated = LowerDistance(a.Start, end) > zone && LowerDistance(a.End, start) > zone;
                    if (!separated && refuseUnresolvedShortPairs)
                        throw new InvalidOperationException("The planar strip endpoints cannot be resolved independently within their tolerance.");
                    return separated;
                }
            }
        }
        return pairs;

        static double RoundedDistance(Point3d a, Point3d b) =>
            a.OffsetFrom(b).Length + CertifiedGeometry.Gamma(8) * (a.OffsetFrom(default).Length + b.OffsetFrom(default).Length);

        static double LowerDistance(Point3d a, Point3d b) =>
            (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().Low;

        static List<LineSpan> ReadLines(Brep body, CancellationToken token)
        {
            var result = new List<LineSpan>();
            for (var i = 0; i < body.Edges.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var edge = body.GetEdge(new(i));
                if (TryReadLineSpan(edge, out var start, out var end))
                    result.Add(new(new(i), start, end, edge.StartVertex, edge.EndVertex, RoundedDistance(start, end), edge.Tolerance, new(start, end)));
            }
            return result;
        }
    }

    private static bool TryReadLineSpan(BrepEdge edge, out Point3d start, out Point3d end)
    {
        start = end = default;
        if (edge.Curve is not (Line3d or LineSegment3d) || !(edge.Interval.Length is > 0 and < double.PositiveInfinity))
            return false;
        start = edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
        end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        return start.IsFinite && end.IsFinite && start != end;
    }

    // The distance to the target line is convex over the source span.
    internal static bool StraightRunOnLine(Point3d start, Point3d end, Point3d targetStart, Point3d targetEnd, double tolerance)
    {
        var axis = targetEnd.OffsetFrom(targetStart);
        var length = axis.Length;
        return length > 0 && double.IsFinite(length) && Within(start) && Within(end);

        bool Within(Point3d point)
        {
            var offset = point.OffsetFrom(targetStart);
            var rounding = CertifiedGeometry.Gamma(16) *
                (point.OffsetFrom(default).Length + targetStart.OffsetFrom(default).Length + targetEnd.OffsetFrom(default).Length) *
                (1 + offset.Length / length);
            return offset.Cross(axis).Length / length + rounding < tolerance;
        }
    }

    private sealed record LineSpan(BrepEdgeId Id, Point3d Start, Point3d End, BrepVertexId? StartVertex, BrepVertexId? EndVertex,
        double Length, double Zone, Bounds3d Bounds);
}
