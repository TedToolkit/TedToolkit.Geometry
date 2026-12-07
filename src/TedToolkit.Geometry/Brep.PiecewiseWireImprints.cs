// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lower-dimensional contacts in boolean/topology_intersector and boolean/merge/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static (Brep Result, Brep ImprintedSecond) MergePiecewiseWithWires(Brep first, Brep second, bool mergeAsSheets,
        double zone, CancellationToken cancellationToken)
    {
        var (left, right) = SplitPiecewiseWires(first, second, zone, cancellationToken);
        if (second._faces.Length == 0)
            return (left.ImprintPiecewiseWireContacts(right, zone, cancellationToken).Body, right);

        var (partition, contributor) = MergePiecewiseFaces(KeepPiecewiseFaces(left), KeepPiecewiseFaces(right),
            mergeAsSheets, zone, cancellationToken);
        contributor = contributor.ImprintPiecewiseWireContacts(left, zone, cancellationToken).Body;
        var imprinted = contributor.AppendPiecewiseWires(right, PiecewiseWireOwnership.Original, zone, cancellationToken);
        var result = partition.AppendPiecewiseWires(left, PiecewiseWireOwnership.WholeShell, zone, cancellationToken);
        result = result.AppendPiecewiseWires(right, PiecewiseWireOwnership.BySpan, zone, cancellationToken);
        return (result.MatchSewnTrimIntervals(0, cancellationToken, makePortable: true),
            imprinted.MatchSewnTrimIntervals(0, cancellationToken, makePortable: true));
    }

    private static Brep KeepPiecewiseFaces(Brep source) => HasUnattachedTopology(source)
        ? BrepStitcher.KeepFaces(source, Enumerable.Repeat(true, source._faces.Length).ToArray(),
            out _, out _, keepRadialOrder: true, keepWires: false)
        : source;

    private static (Brep First, Brep Second) SplitPiecewiseWires(Brep first, Brep second, double zone,
        CancellationToken cancellationToken)
    {
        var left = ReadPiecewiseWireStations(first, second, zone, cancellationToken);
        var right = ReadPiecewiseWireStations(second, first, zone, cancellationToken);
        if (left.Count != 0 && right.Count != 0)
        {
            var leftBounds = left.Keys.ToDictionary(id => id, id => first.GetEdgeBounds(id));
            var rightBounds = right.Keys.ToDictionary(id => id, id => second.GetEdgeBounds(id));
            var overlaps = new List<(BrepEdgeId First, BrepEdgeId Second, ParameterInterval Left, ParameterInterval Right)>();
            foreach (var (leftId, firstBounds) in leftBounds)
            foreach (var (rightId, secondBounds) in rightBounds)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (firstBounds.MinimumDistanceTo(secondBounds) > zone)
                    continue;
                var hits = IntersectPiecewiseWires(first.GetEdge(leftId), second.GetEdge(rightId), zone);
                foreach (var point in hits.Points)
                {
                    left[leftId].Add(point.First);
                    right[rightId].Add(point.Second);
                }
                foreach (var (a, b) in hits.Overlaps)
                {
                    left[leftId].Add(a.Min);
                    left[leftId].Add(a.Max);
                    right[rightId].Add(b.Min);
                    right[rightId].Add(b.Max);
                    overlaps.Add((leftId, rightId, a, b));
                }
            }
            foreach (var (a, b, leftRange, rightRange) in overlaps)
                AlignPiecewiseWireStations(first.GetEdge(a), left[a], leftRange,
                    second.GetEdge(b), right[b], rightRange, zone, cancellationToken);
        }
        return (first.ApplyPiecewiseWireStations(left, zone, cancellationToken), second.ApplyPiecewiseWireStations(right, zone, cancellationToken));
    }

    private static Dictionary<BrepEdgeId, SortedSet<double>> ReadPiecewiseWireStations(Brep source, Brep other, double zone,
        CancellationToken cancellationToken)
    {
        var stations = new Dictionary<BrepEdgeId, SortedSet<double>>();
        foreach (var id in source.ReadPiecewiseWireIds())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = source.GetEdge(id);
            var cuts = new SortedSet<double>();
            if (other._faces.Length != 0)
                ReadWireFaceStations(other, edge, zone, cuts);
            foreach (var shell in other._shells)
                if (shell.Vertex is { } vertex)
                    AddPiecewiseWirePointStation(edge, other.GetVertex(vertex).Point, cuts, zone);
            stations.Add(id, cuts);
        }
        return stations;
    }

    private static void ReadWireFaceStations(Brep other, BrepEdge edge, double zone, SortedSet<double> cuts)
    {
        var curve = edge.Curve;
        var range = edge.Interval;
        var conic = ReadPiecewiseWireConic(curve);
        if (conic.HasValue || curve is Parabola3d or Hyperbola3d or Polyline3d)
        {
            var (spline, _) = ReadPiecewiseWireSpline(edge);
            curve = spline;
            range = new(spline.DomainStart, spline.DomainEnd);
        }
        var hits = other.IntersectCurve(curve, zone, range, zone);
        foreach (var group in hits.Points)
            foreach (var point in group.Witnesses)
                cuts.Add(Map(point.Contact.CurveParameter));
        foreach (var group in hits.Overlaps)
            foreach (var overlap in group.Witnesses)
            {
                cuts.Add(Map(overlap.Contact.CurveParameters.Min));
                cuts.Add(Map(overlap.Contact.CurveParameters.Max));
            }

        double Map(double parameter) => MapPiecewiseWireParameter(edge, curve, conic, parameter);
    }

    private static void AlignPiecewiseWireStations(BrepEdge first, SortedSet<double> left, ParameterInterval leftRun,
        BrepEdge second, SortedSet<double> right, ParameterInterval rightRun, double zone, CancellationToken cancellationToken)
    {
        foreach (var parameter in left.GetViewBetween(leftRun.Min, leftRun.Max))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (leftRun.Min < parameter && parameter < leftRun.Max)
                AddPiecewiseWirePointStation(second with { Interval = rightRun }, first.Curve.Evaluate(parameter), right, zone);
        }
        foreach (var parameter in right.GetViewBetween(rightRun.Min, rightRun.Max))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (rightRun.Min < parameter && parameter < rightRun.Max)
                AddPiecewiseWirePointStation(first with { Interval = leftRun }, second.Curve.Evaluate(parameter), left, zone);
        }
    }

    private static void AddPiecewiseWirePointStation(BrepEdge edge, Point3d point, SortedSet<double> cuts, double zone)
    {
        var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, zone);
        foreach (var hit in BrepCurveGeometry.SolvePoint(edge, point, options))
            cuts.Add(hit.Parameters.Min);
    }

    private Brep ApplyPiecewiseWireStations(Dictionary<BrepEdgeId, SortedSet<double>> stations, double zone,
        CancellationToken cancellationToken)
    {
        var vertices = new List<BrepVertex>(_vertices);
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        foreach (var (id, candidates) in stations)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            var previous = edge.Interval.Min;
            List<(double, BrepVertexId)>? interior = null;
            foreach (var parameter in candidates)
            {
                if (!(previous < parameter && parameter < edge.Interval.Max) ||
                    edge.Curve.ApproximateLength(4, new(previous, parameter)) <= zone ||
                    edge.Curve.ApproximateLength(4, new(parameter, edge.Interval.Max)) <= zone)
                    continue;
                (interior ??= []).Add((parameter, new(vertices.Count)));
                vertices.Add(new(edge.Curve.Evaluate(parameter)) { Tolerance = edge.Tolerance });
                previous = parameter;
            }
            if (interior is not null)
                cuts.Add(id, interior);
        }
        return ApplyBoundarySplits([.. vertices], cuts, cancellationToken, preserveMatchedTrimParameters: true).Body;
    }

    private BrepEdgeId[] ReadPiecewiseWireIds() => _shells.SelectMany(shell => shell.WireEdges.ToArray())
        .Distinct().Where(id => GetRadialEdgeUses(id).IsEmpty).ToArray();
}
