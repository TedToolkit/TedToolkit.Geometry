// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Union wire selection and placement in boolean/merge/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep MergeSweptRails(Brep swept, double tolerance, CancellationToken cancellationToken)
    {
        var wireIds = swept._shells.SelectMany(shell => shell.WireEdges.ToArray()).Distinct().ToArray();
        if (wireIds.Length == 0)
            return this;

        var graph = new ProtoTopologyManager(tolerance, tolerance);
        var endpoints = new List<(BrepVertex Vertex, ProtoVertexId? Contact)>();
        var sourceVertices = new Dictionary<BrepVertexId, int>();
        var rails = new List<(BrepEdge Edge, ParameterInterval Interval, int Start, int End, BrepRegionId Region)>();
        foreach (var wireId in wireIds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!swept.GetRadialEdgeUses(wireId).IsEmpty)
                continue;
            var edge = swept.GetEdge(wireId);
            var hits = IntersectCurve(edge.Curve, tolerance, edge.Interval, tolerance);
            var stations = new SortedSet<double> { edge.Interval.Min, edge.Interval.Max };
            foreach (var group in hits.Points)
                foreach (var contact in group.Witnesses)
                    stations.Add(edge.Interval.Clamp(contact.Contact.CurveParameter));
            foreach (var group in hits.Overlaps)
                foreach (var contact in group.Witnesses)
                {
                    stations.Add(edge.Interval.Clamp(contact.Contact.CurveParameters.Min));
                    stations.Add(edge.Interval.Clamp(contact.Contact.CurveParameters.Max));
                }

            var sites = stations.ToArray();
            var internalEnds = new Dictionary<double, int>();
            for (var i = 1; i < sites.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var interval = new ParameterInterval(sites[i - 1], sites[i]);
                var first = edge.Curve.Evaluate(interval.Min);
                var last = edge.Curve.Evaluate(interval.Max, SplineKnotSide.Left);
                if (first.OffsetFrom(last).Length <= tolerance)
                    continue;
                var side = ClassifyPoint(edge.Curve.Evaluate(interval.Midpoint), tolerance: tolerance, bodyTolerance: tolerance);
                if (side.Boundary.HasValue)
                    continue;
                var region = side.Region ?? throw new InvalidOperationException("The swept rail's region could not be resolved.");
                if (!GetRegion(region).IsVoid)
                    continue;
                rails.Add((edge, interval, ReadEndpoint(interval.Min, first), ReadEndpoint(interval.Max, last), region));
            }

            int ReadEndpoint(double parameter, Point3d point)
            {
                var original = parameter == edge.Interval.Min ? edge.StartVertex :
                    parameter == edge.Interval.Max ? edge.EndVertex : null;
                if (original is { } id && sourceVertices.TryGetValue(id, out var existing))
                    return existing;
                if (internalEnds.TryGetValue(parameter, out existing))
                    return existing;

                var hit = ClassifyPoint(point, tolerance: tolerance, bodyTolerance: tolerance);
                ProtoVertexId? contact = null;
                var vertex = original is { } source ? swept.GetVertex(source) : new BrepVertex(point) { Tolerance = edge.Tolerance };
                if (hit.Boundary is { } boundary)
                {
                    contact = graph.AddVertex(point, tolerance);
                    graph.AddDefinition(contact.Value, new(point, tolerance, new(this, boundary)));
                }
                var index = endpoints.Count;
                endpoints.Add((vertex, contact));
                internalEnds.Add(parameter, index);
                if (original is { } saved)
                    sourceVertices.Add(saved, index);
                return index;
            }
        }
        if (rails.Count == 0)
            return this;

        var imprint = graph.ImprintBoundaryAndFaceVertices(this, cancellationToken);
        var anchored = imprint.Body;
        var vertices = new List<BrepVertex>(anchored._vertices);
        var endpointIds = new BrepVertexId[endpoints.Count];
        for (var i = 0; i < endpoints.Count; i++)
        {
            var (vertex, contact) = endpoints[i];
            if (contact is { } key)
                endpointIds[i] = imprint.Vertices[new(key, 0, false)];
            else
            {
                endpointIds[i] = new(vertices.Count);
                vertices.Add(vertex);
            }
        }

        var edges = new List<BrepEdge>(anchored._edges);
        var shells = new List<BrepShell>(anchored._shells);
        var memberships = anchored._regions.Select(region => region.Shells.ToArray().ToList()).ToArray();
        foreach (var rail in rails)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var start = endpointIds[rail.Start];
            var end = endpointIds[rail.End];
            if (start == end)
                throw new InvalidOperationException("The swept rail collapses at its imprinted endpoints.");
            var edgeId = new BrepEdgeId(edges.Count);
            edges.Add(rail.Edge with { Interval = rail.Interval, StartVertex = start, EndVertex = end });
            memberships[rail.Region.Index].Add(new(shells.Count));
            shells.Add(new(rail.Region, [], [edgeId]));
        }
        var regions = anchored._regions.Select((region, i) =>
            new BrepRegion(region.IsExterior, memberships[i].ToArray(), region.IsVoid)).ToArray();
        BrepEdgeUseReference[]?[]? radial = null;
        if (anchored._authoredRadialUses is not null)
        {
            radial = new BrepEdgeUseReference[]?[edges.Count];
            anchored._authoredRadialUses.CopyTo(radial, 0);
        }
        return BrepStitcher.JoinShellsAtSharedVertices(
            new([.. vertices], [.. edges], anchored._loops, anchored._faces, [.. shells], regions, radial, tolerance: Tolerance));
    }
}
