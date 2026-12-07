// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the wire and shell-vertex placement in boolean/merge/p4.rs and p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private enum PiecewiseWireOwnership { Original, WholeShell, BySpan }

    private (Brep Body, Dictionary<BrepVertexId, BrepVertexId> Vertices, HashSet<BrepEdgeId> Absorbed)
        ImprintPiecewiseWireContacts(Brep source, double zone, CancellationToken cancellationToken)
    {
        var wires = source.ReadPiecewiseWireIds();
        var sites = new HashSet<BrepVertexId>();
        var contacts = new Dictionary<BrepVertexId, ProtoVertexId>();
        var graph = new ProtoTopologyManager(zone, zone);
        var targetPreparation = PrepareRayQueries();
        foreach (var id in wires)
        {
            var edge = source.GetEdge(id);
            AddContact(edge.StartVertex!.Value);
            AddContact(edge.EndVertex!.Value);
        }
        foreach (var shell in source._shells)
            if (shell.Vertex is { } vertex)
                AddContact(vertex);

        var imprint = graph.ImprintBoundaryAndFaceVertices(this, cancellationToken);
        var body = imprint.Body;
        var bodyPreparation = ReferenceEquals(body, this) ? targetPreparation : body.PrepareRayQueries();
        var endpoints = contacts.ToDictionary(site => site.Key, site => imprint.Vertices[new(site.Value, 0, false)]);
        var absorbed = new HashSet<BrepEdgeId>();
        foreach (var id in wires)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = source.GetEdge(id);
            if (!endpoints.TryGetValue(edge.StartVertex!.Value, out var from) ||
                !endpoints.TryGetValue(edge.EndVertex!.Value, out var to))
                continue;
            var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var hit = body.FindPointBoundary(midpoint, zone, zone, bodyPreparation);
            if (hit is { Edge: { } mate } && body.CoversPiecewiseWire(mate, edge, from, to, zone))
                absorbed.Add(id);
            else if (hit is { Face: { } face, Edge: null, Vertex: null })
            {
                var (span, conic) = ReadPiecewiseWireSpline(edge);
                var section = edge with { StartVertex = from, EndVertex = to };
                if (conic.HasValue || edge.Curve is Hyperbola3d)
                {
                    if (conic is { Scale: < 0 })
                        span = span.Reverse();
                    section = section with { Curve = span, Interval = new(span.DomainStart, span.DomainEnd) };
                }
                var trace = ReadCutterTrace(body.GetFace(face), section.Curve, span, zone, cancellationToken) ??
                    throw new NotSupportedException("The coincident wire has no supported face parameter trace.");
                body = body.InsertFaceSection(face, section, trace.ParameterCurve, zone, cancellationToken).Body;
                bodyPreparation = body.PrepareRayQueries();
                absorbed.Add(id);
            }
        }
        return (body, endpoints, absorbed);

        void AddContact(BrepVertexId id)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!sites.Add(id))
                return;
            var position = source.GetVertex(id).Point;
            if (FindPointBoundary(position, zone, zone, targetPreparation) is not { } boundary)
                return;
            var vertex = graph.AddVertex(boundary.Point, zone);
            graph.AddDefinition(vertex, new(boundary.Point, zone, new(this, boundary)));
            contacts.Add(id, vertex);
        }
    }

    private bool CoversPiecewiseWire(BrepEdgeId candidate, BrepEdge source, BrepVertexId from, BrepVertexId to, double zone)
    {
        var target = GetEdge(candidate);
        if (!(target.StartVertex == from && target.EndVertex == to || target.StartVertex == to && target.EndVertex == from))
            return false;
        if (ReferenceEquals(target.Curve, source.Curve) && target.Interval == source.Interval)
            return true;
        return IntersectPiecewiseWires(target, source, zone).Overlaps.Any(hit =>
            Covers(target, hit.First) && Covers(source, hit.Second));

        bool Covers(BrepEdge edge, ParameterInterval interval) =>
            CoversEnd(edge, edge.Interval.Min, interval.Min) && CoversEnd(edge, interval.Max, edge.Interval.Max);

        bool CoversEnd(BrepEdge edge, double from, double to) => from == to ||
            edge.Curve.ApproximateLength(4, new(from, to)) <= zone;
    }

    private Brep AppendPiecewiseWires(Brep source, PiecewiseWireOwnership ownership, double zone, CancellationToken cancellationToken)
    {
        if (!HasUnattachedTopology(source))
            return this;

        var (body, mappedVertices, absorbed) = ownership == PiecewiseWireOwnership.Original
            ? (this, new Dictionary<BrepVertexId, BrepVertexId>(), new HashSet<BrepEdgeId>())
            : ImprintPiecewiseWireContacts(source, zone, cancellationToken);
        var vertices = new List<BrepVertex>(body._vertices);
        var edges = new List<BrepEdge>(body._edges);
        var shells = new List<BrepShell>(body._shells);
        var memberships = body._regions.Select(region => region.Shells.ToArray().ToList()).ToArray();
        var joined = new HashSet<BrepVertexId>();
        foreach (var shell in source._shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var wires = shell.WireEdges.ToArray().Where(id => !absorbed.Contains(id) && source.GetRadialEdgeUses(id).IsEmpty);
            BrepRegionId? owner = ownership == PiecewiseWireOwnership.Original ? shell.Region : null;
            foreach (var id in wires)
            {
                var edge = source.GetEdge(id);
                var region = owner ?? FindRegion(edge.Curve.Evaluate(edge.Interval.Midpoint));
                if (ownership == PiecewiseWireOwnership.WholeShell)
                    owner = region;
                memberships[region.Index].Add(new(shells.Count));
                shells.Add(new(region, [], [new(edges.Count)]));
                edges.Add(edge with { StartVertex = Map(edge.StartVertex!.Value), EndVertex = Map(edge.EndVertex!.Value) });
            }
            if (shell.Vertex is { } vertex && !mappedVertices.ContainsKey(vertex))
            {
                var region = owner ?? FindRegion(source.GetVertex(vertex).Point);
                memberships[region.Index].Add(new(shells.Count));
                shells.Add(new(region, [], [], Map(vertex)));
            }
        }
        if (shells.Count == body._shells.Length)
            return body;
        var regions = body._regions.Select((region, i) => new BrepRegion(region.IsExterior, [.. memberships[i]], region.IsVoid)).ToArray();
        BrepEdgeUseReference[]?[]? radial = null;
        if (body._authoredRadialUses is not null)
        {
            radial = new BrepEdgeUseReference[]?[edges.Count];
            body._authoredRadialUses.CopyTo(radial, 0);
        }
        return BrepStitcher.JoinShellsAtSharedVertices(
            new([.. vertices], [.. edges], body._loops, body._faces, [.. shells], regions, radial, tolerance: body.Tolerance), joined);

        BrepRegionId FindRegion(Point3d site) => body.ClassifyPoint(site, includeBoundary: false, tolerance: zone, bodyTolerance: zone).Region ??
            throw new InvalidOperationException("The wire or shell vertex has no resolved containing region.");

        BrepVertexId Map(BrepVertexId id)
        {
            if (!mappedVertices.TryGetValue(id, out var target))
            {
                mappedVertices.Add(id, target = new(vertices.Count));
                vertices.Add(source.GetVertex(id));
            }
            joined.Add(target);
            return target;
        }
    }
}
