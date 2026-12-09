// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shared boundary subdivision pass in boolean/topology_intersector/p2.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private List<ProtoEdgeId> AlignImprintedBoundarySections(SortedSet<int> edges, CancellationToken cancellationToken)
    {
        var originalSections = edges.ToArray();
        foreach (var index in originalSections)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new ProtoEdgeId(index);
            var section = GetEdge(id);
            if (!HasSingleGuide(section) || section.Definition is not { Sources: { } sources } definition)
                continue;
            var first = ReadBoundarySource(section, sources.First, definition.FirstTrim, isSecond: false, cancellationToken);
            var second = ReadBoundarySource(section, sources.Second, definition.SecondTrim, isSecond: true, cancellationToken);
            section = section with { Definition = definition with { Sources = new(first, second) } };
            // A section can end within tolerance of an original vertex while its authored
            // endpoint lies on an incident edge. Reuse the station on this particular section.
            var start = AlignBoundaryEnd(section, section.Start, section.StartDefinition, section.Interval.Min, SplineKnotSide.Right,
                cancellationToken);
            var end = AlignBoundaryEnd(section, section.End, section.EndDefinition, section.Interval.Max, SplineKnotSide.Left,
                cancellationToken);
            section = section with { StartDefinition = start, EndDefinition = end };
            _edges[index] = section;
        }

        var known = new Dictionary<(ImprintSource First, ImprintSource Second), List<(ProtoVertexId Vertex, int Definition)>>();
        foreach (var vertex in VertexIds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var definitions = GetDefinitions(vertex);
            for (var i = 0; i < definitions.Length; i++)
            {
                var contact = definitions[i];
                if (ReadImprintSource(contact.First) is not { } first || ReadImprintSource(contact.Second) is not { } second)
                    continue;
                if (!known.TryGetValue((first, second), out var sites))
                    known.Add((first, second), sites = []);
                sites.Add((vertex, i));
            }
        }

        var ordered = new List<ProtoEdgeId>(originalSections.Length);
        foreach (var index in originalSections)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = ClipPairedOutsideSection(new(index), known, edgeOnly: false, cancellationToken);
            ordered.Add(id);
            var section = GetEdge(id);
            if (!HasSingleGuide(section) || section.Definition?.Sources is not { } sources ||
                ReadImprintSource(sources.First) is not { } a || ReadImprintSource(sources.Second) is not { } b ||
                !known.TryGetValue((a, b), out var sites))
                continue;
            var cuts = new SortedDictionary<double, (ProtoVertexId Vertex, int Definition)>();
            foreach (var site in sites)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (site.Vertex == section.Start && site.Definition == section.StartDefinition ||
                    site.Vertex == section.End && site.Definition == section.EndDefinition)
                    continue;
                var contact = GetDefinitions(site.Vertex)[site.Definition];
                if (!MatchesCrossingSources(contact, sources.First, sources.Second) ||
                    ReadInteriorDrop(section.Curve, section.Interval, contact.Position, _contactTolerance) is not { } t)
                    continue;
                cuts.TryAdd(t, site);
            }
            foreach (var (parameter, contact) in cuts)
            {
                // Imprinting reuses a placed topological site with its own tolerance. The larger
                // end margin used when creating a new site would discard existing short edges.
                if (PrepareSplit(GetEdge(id), parameter, cancellationToken, definitionEndFactor: 1) is not { } split ||
                    CenterImprintSources(split.Lower) is not { } lower || CenterImprintSources(split.Upper) is not { } upperPart)
                    continue;
                // Reuse the published vertex and its boundary parameters in each operand.
                var upper = ReplaceSplitEdge(id, split with { Lower = lower, Upper = upperPart }, contact.Vertex, contact.Definition);
                ordered.Add(upper);
                id = upper;
            }
        }
        // A new boundary station must see aliases split throughout the entire first pass.
        for (var i = 0; i < ordered.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ordered[i] = ClipPairedOutsideSection(ordered[i], known, edgeOnly: true, cancellationToken);
        }
        return ordered;
    }

    private static bool HasSingleGuide(ProtoEdge section) => section.OtherCurves.IsEmpty && !section.PrimaryGeometry.HasValue;

    private int? AlignBoundaryEnd(ProtoEdge section, ProtoVertexId? endpoint, int? definitionIndex, double t, SplineKnotSide side,
        CancellationToken cancellationToken)
    {
        if (endpoint is not { } vertex || definitionIndex is not { } index ||
            section.Definition is not { Sources: { } sources } definition)
            return definitionIndex;
        var original = GetDefinitions(vertex)[index];
        var point = section.Curve.Evaluate(t, side);
        var first = OnBoundary(sources.First, original.First, definition.FirstTrim);
        var second = OnBoundary(sources.Second, original.Second, definition.SecondTrim);
        if (first is not { } a || second is not { } b || first == original.First && second == original.Second)
            return index;
        var definitions = GetDefinitions(vertex);
        for (var i = 0; i < definitions.Length; i++)
        {
            var other = definitions[i];
            if (MatchesCrossingSources(other, a, b) && other.Position.OffsetFrom(point).Length <= definition.Tolerance)
                return i;
        }
        var aligned = definitions.Length;
        AddDefinition(vertex, new(point, definition.Tolerance, a, b));
        return aligned;

        ProtoBoundaryContact? OnBoundary(ProtoBoundaryContact source, ProtoBoundaryContact? old, ICurve2d? trim)
        {
            if (old is not { } contact || !ReferenceEquals(contact.Body, source.Body))
                return null;
            if (contact.KeepImprintStation)
                return contact;
            if (source.Witness.Edge is not { } id)
            {
                if (contact.Witness.Vertex is not { } vertex || source.Witness.Face is not { } face || trim is null)
                    return contact;
                var uv = trim.Evaluate(t);
                var location = source.Body.ClassifyFaceUv(face, uv, tolerance: 0);
                if (location.Edge is not { } boundary || source.Body.ClosestPointOnEdge(boundary, point, 0) is not
                    { EdgeParameter: { } station } placed)
                    return contact;
                var boundaryEdge = source.Body.GetEdge(boundary);
                if (boundaryEdge.StartVertex != vertex && boundaryEdge.EndVertex != vertex ||
                    !(boundaryEdge.Interval.Min < station && station < boundaryEdge.Interval.Max) ||
                    !(placed.Distance <= CertifiedGeometry.Gamma(64) * point.MaximumMagnitude))
                    return contact;
                return source with
                {
                    Witness = new(placed.Point, placed.Distance, edge: boundary, edgeParameter: station, edgeSide: placed.EdgeSide,
                        face: face, surfaceParameters: uv),
                };
            }
            var edge = source.Body.GetEdge(id);
            if (contact.Witness.Edge == id ||
                contact.Witness.Vertex is { } at && (edge.StartVertex == at || edge.EndVertex == at) &&
                contact.Witness.Point.OffsetFrom(point).Length <= CertifiedGeometry.Gamma(64) * point.MaximumMagnitude)
                return contact;
            var tolerance = definition.Tolerance + edge.Tolerance;
            if (source.Body.ClosestPointOnEdge(id, point, 0) is not { EdgeParameter: { } from } foot || !(foot.Distance <= tolerance))
                return null;
            var other = side == SplineKnotSide.Right
                ? section.Curve.Evaluate(section.Interval.Max, SplineKnotSide.Left)
                : section.Curve.Evaluate(section.Interval.Min, SplineKnotSide.Right);
            if (source.Body.ClosestPointOnEdge(id, other, 0) is not { EdgeParameter: { } to } far || !(far.Distance <= tolerance) ||
                from == to || !HaveCertifiedSameRun(section.Guide, new(edge.Curve, new(from, to)),
                    side == SplineKnotSide.Right ? from > to : from < to, tolerance, cancellationToken))
                return null;
            return source with
            {
                Witness = new(foot.Point, foot.Distance, edge: id, edgeParameter: from, edgeSide: foot.EdgeSide,
                    face: source.Witness.Face, surfaceParameters: trim?.Evaluate(t)),
            };
        }
    }

    private ProtoBoundaryContact ReadBoundarySource(ProtoEdge section, ProtoBoundaryContact source, ICurve2d? trim,
        bool isSecond, CancellationToken cancellationToken)
    {
        if (!source.IsOnFace || source.Witness.Face is not { } face || trim is null ||
            section.Start is not { } start || section.End is not { } end ||
            start == end && section.StartDefinition == section.EndDefinition)
            return source;
        var body = source.Body;
        var p = section.Curve.Evaluate(section.Interval.Min, SplineKnotSide.Right);
        var q = section.Curve.Evaluate(section.Interval.Max, SplineKnotSide.Left);
        var middle = section.Interval.Midpoint;
        ProtoBoundaryContact? boundary = null;
        foreach (var id in body.GetFaceEdgeIds(face))
        {
            var edge = body.GetEdge(id);
            if (!HasContact(start, id, edge) && !HasContact(end, id, edge))
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var tolerance = Math.Max(_contactTolerance, body.Tolerance) + edge.Tolerance;
            if (body.ClosestPointOnEdge(id, p, 0) is not { EdgeParameter: { } from } a || !(a.Distance <= tolerance) ||
                body.ClosestPointOnEdge(id, q, 0) is not { EdgeParameter: { } to } b || !(b.Distance <= tolerance) || from == to)
                continue;
            // A nearby vertex can belong to more than one section. Require the guide itself to
            // reach the edge at an end before reassigning the face section to that boundary.
            var roundoff = CertifiedGeometry.Gamma(64) * Math.Max(p.MaximumMagnitude, q.MaximumMagnitude);
            if (Math.Min(a.Distance, b.Distance) > roundoff)
                continue;
            var interval = new ParameterInterval(from, to);
            var guide = new ProtoEdgeCurve(edge.Curve, interval);
            // A real cap lens can end on both rims and still have two distinct boundary arcs.
            if (KeepDistinctBooleanRims && section.Definition?.Sources is { } sources &&
                ReadBooleanCapRim(section.Guide, isSecond ? sources.First : sources.Second) is { } otherRim &&
                ProvesDistinctBooleanRimRuns(otherRim, new(guide, body, id, face), cancellationToken))
                continue;
            if (!HaveCertifiedSameRun(section.Guide, guide, from > to, tolerance, cancellationToken))
                continue;
            if (body.ClosestPointOnEdge(id, section.Curve.Evaluate(middle), 0) is not { EdgeParameter: { } at } foot ||
                !(foot.Distance <= tolerance && interval.Contains(at)))
                continue;
            if (boundary.HasValue)
                return source;
            boundary = source with
            {
                Witness = new(foot.Point, foot.Distance, edge: id, edgeParameter: at, edgeSide: foot.EdgeSide,
                    face: face, surfaceParameters: trim.Evaluate(middle)),
            };
        }
        return boundary ?? source;

        bool HasContact(ProtoVertexId vertex, BrepEdgeId id, BrepEdge edge)
        {
            foreach (var definition in GetDefinitions(vertex))
            {
                var contact = isSecond ? definition.Second : definition.First;
                if (contact is not { } existing || !ReferenceEquals(existing.Body, body))
                    continue;
                if (existing.Witness.Edge == id ||
                    existing.Witness.Vertex is { } v && (edge.StartVertex == v || edge.EndVertex == v))
                    return true;
            }
            return false;
        }
    }

    private static ProtoEdge? CenterImprintSources(ProtoEdge section)
    {
        if (section.Definition is not { Sources: { } sources } definition)
            return null;
        var middle = section.Interval.Midpoint;
        var point = section.Curve.Evaluate(middle);
        return Center(sources.First, definition.FirstTrim) is { } a && Center(sources.Second, definition.SecondTrim) is { } b
            ? section with { Definition = definition with { Sources = new(a, b) } }
            : null;

        ProtoBoundaryContact? Center(ProtoBoundaryContact source, ICurve2d? trim)
        {
            if (source.IsOnFace && source.Witness.Face is { } face && trim is not null)
            {
                var uv = trim.Evaluate(middle);
                var lifted = source.Body.GetFace(face).Surface.EvaluateForTrim(uv).Point;
                var gap = lifted.OffsetFrom(point).Length;
                return gap <= definition.Tolerance
                    ? source with { Witness = new(lifted, gap, face: face, surfaceParameters: uv) }
                    : null;
            }
            return TryReproject(source, point, out var projected) && projected is { } found &&
                found.Witness.Edge == source.Witness.Edge && found.Witness.Distance <= definition.Tolerance
                ? found : null;
        }
    }

    private static ImprintSource? ReadImprintSource(ProtoBoundaryContact? contact) =>
        contact is not { } source || source.Witness.Vertex.HasValue ? null :
        source.Witness.Edge is { } edge ? new(edge, null) :
        source.Witness.Face is { } face ? new(null, face) : null;

    private readonly record struct ImprintSource(BrepEdgeId? Edge, BrepFaceId? Face);
}
