// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the paired face traversal and capture distance in boolean/topology_intersector/p2.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal sealed record ProtoBodyFaceIntersections(Brep First, Brep Second, ProtoTopologyManager Topology,
    ImmutableArray<ProtoEdgeId> Edges, ImmutableArray<ProtoVertexId> IsolatedVertices, ImmutableArray<ProtoFaceId> CoincidentFaces)
{
    internal bool HasOutsideTangentCylinderBox { get; init; }
    internal TangentBoxEndpointAuthority? TangentEndpoints { get; init; }
}

internal sealed partial class ProtoTopologyManager
{
    internal static ProtoBodyFaceIntersections IntersectBodyFaces(Brep first, Brep second, double tolerance,
        CancellationToken cancellationToken = default, bool applyBooleanStripRules = false, bool tryRoundedSlabContact = false,
        bool preferRegularRuledSections = false, bool tryPositiveTangentCylinderBox = false,
        bool tryOutsideTangentCylinderBox = false)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (ReferenceEquals(first, second))
            second = second.Copy();

        ProtoLineVertexSplits? firstSplits = null;
        ProtoLineVertexSplits? secondSplits = null;
        if (applyBooleanStripRules)
        {
            secondSplits = SplitLineEdgesAtVertices(first, second, cancellationToken);
            second = secondSplits.Body;
            firstSplits = SplitLineEdgesAtVertices(second, first, cancellationToken);
            first = firstSplits.Body;
        }

        var linePairs = applyBooleanStripRules
            ? FindCoincidentLineEdges(first, second, cancellationToken, firstSplits, secondSplits)
            : null;
        var left = ReadBoxes(first);
        var right = ReadBoxes(second);
        var withoutBounds = right.Where(face => !face.Box.HasValue).ToArray();
        var enclosure = Bounds3d.Empty;
        foreach (var face in right)
            if (face.Box is { } box)
                enclosure = enclosure.Union(box);
        var index = !enclosure.IsInitial && double.IsFinite(enclosure.MaximumLength) ? new SpatialTree<FaceBounds>(enclosure) : null;
        foreach (var face in right)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face.Box is { } box)
                index?.Add(box, face);
        }

        var prepared = new List<PreparedFacePair>();
        foreach (var a in left)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var search = a.Box?.Expand(tolerance);
            var candidates = index is not null && search is { Min.IsFinite: true, Max.IsFinite: true } box && double.IsFinite(box.MaximumLength)
                ? index.Query(box).Select(entry => entry.Item!).Concat(withoutBounds).OrderBy(face => face.Id.Index)
                : (IEnumerable<FaceBounds>)right;
            foreach (var b in candidates)
            {
                var pair = PrepareFacePair((first, a.Id), (second, b.Id), tolerance, cancellationToken,
                    suppressPlanarStripCrossings: applyBooleanStripRules, linePairs: linePairs,
                    preferRegularRuledSections: preferRegularRuledSections);
                if (pair.Sections.Count > 0 || pair.Points.Count > 0)
                    prepared.Add(pair);
            }
        }

        TangentBoxEndpointAuthority? positiveTangentEndpoints = null;
        if (tryPositiveTangentCylinderBox)
            TryPreparePositiveTangentCylinderBox(prepared, first, second, tolerance, cancellationToken, out positiveTangentEndpoints);
        TangentBoxEndpointAuthority? outsideTangentEndpoints = null;
        var outsideTangentCylinderBox = tryOutsideTangentCylinderBox &&
            TryPrepareOutsideTangentCylinderBox(prepared, first, second, tolerance, cancellationToken, out outsideTangentEndpoints);

        // Publish relationships only after every candidate pair has finished its geometric search.
        var capture = Math.Max(.01, Math.Min(double.MaxValue, tolerance * 2000));
        capture = LimitByVertexSpacing(first, capture, tolerance, cancellationToken);
        capture = LimitByVertexSpacing(second, capture, tolerance, cancellationToken);
        var graph = new ProtoTopologyManager(capture, tolerance) { KeepDistinctBooleanRims = applyBooleanStripRules };
        if (positiveTangentEndpoints is { } tangent)
            graph._positiveTangentImprint = (tangent.CylinderFirst ? second : first, tangent);
        if (applyBooleanStripRules)
        {
            graph.SetCoincidentLineEdges(first, second, linePairs!);
            DropCurvedStripCrossings(prepared, tolerance, cancellationToken);
            foreach (var pair in prepared)
                DropDuplicateEdgeRuns(pair, tolerance, cancellationToken);
            if (tryRoundedSlabContact)
                graph.HasRoundedSlabContact = TryPairRoundedSlabContact(prepared, tolerance, cancellationToken);
            graph.SetDeclaredContacts(ReadPlanarStripContacts(prepared, tolerance, cancellationToken));
        }
        var edges = new SortedSet<int>();
        var isolated = new SortedSet<int>();
        var coincidences = new SortedSet<int>();
        if (firstSplits is not null && secondSplits is not null)
        {
            if (firstSplits.EdgePieces.Count != 0)
                (graph._lineVertexSplitOrigins ??= new()).Add(first, firstSplits.EdgePieces);
            if (secondSplits.EdgePieces.Count != 0)
                (graph._lineVertexSplitOrigins ??= new()).Add(second, secondSplits.EdgePieces);
            foreach (var (source, split) in secondSplits.RelatedVertices)
                PublishSplit(source, split);
            foreach (var (source, split) in firstSplits.RelatedVertices)
                PublishSplit(split, source);
        }
        foreach (var pair in prepared)
        {
            var applied = graph.ApplyFacePair(pair, tolerance, cancellationToken);
            foreach (var edge in applied.Edges.Span)
                edges.Add(edge.Index);
            foreach (var vertex in applied.IsolatedVertices.Span)
                isolated.Add(vertex.Index);
            if (applied.CoincidentFace is { } coincident)
                coincidences.Add(coincident.Index);
        }
        if (linePairs is { Count: > 0 } && coincidences.Count != 0)
            graph.CompleteLineEdgeFaceContacts(first, second, edges, tolerance, cancellationToken);
        var sections = applyBooleanStripRules && coincidences.Count != 0
            ? graph.AlignImprintedBoundarySections(edges, cancellationToken)
            : edges.Select(id => new ProtoEdgeId(id));
        cancellationToken.ThrowIfCancellationRequested();
        return new(first, second, graph, [.. sections],
            [.. isolated.Select(id => new ProtoVertexId(id)).Where(id => graph.GetIncidentEdges(id).IsEmpty)],
            [.. coincidences.Select(id => new ProtoFaceId(id))])
        {
            HasOutsideTangentCylinderBox = outsideTangentCylinderBox,
            TangentEndpoints = outsideTangentEndpoints ?? positiveTangentEndpoints,
        };

        void PublishSplit(BrepVertexId a, BrepVertexId b)
        {
            var x = first.GetVertex(a);
            var y = second.GetVertex(b);
            var position = x.Point.Midpoint(y.Point);
            var contactA = new ProtoBoundaryContact(first, new(x.Point, 0, vertex: a), SourceTolerance: x.Tolerance);
            var contactB = new ProtoBoundaryContact(second, new(y.Point, 0, vertex: b), SourceTolerance: y.Tolerance);
            if (graph.FindOrAddIntersectionVertex(position, Math.Max(tolerance, Math.Max(x.Tolerance, y.Tolerance)), contactA, contactB,
                    cancellationToken: cancellationToken) is { } contact)
            {
                isolated.Add(contact.Vertex.Index);
                graph.RecordLineVertexPair(first, a, second, b, x.Tolerance + y.Tolerance);
            }
        }

        FaceBounds[] ReadBoxes(Brep body)
        {
            var boxes = new FaceBounds[body.Faces.Length];
            for (var i = 0; i < boxes.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                Bounds3d? box = null;
                try
                {
                    var bounds = body.GetFaceBounds(id, modelTolerance: Math.Max(tolerance, body.Tolerance));
                    if (!bounds.IsInitial && bounds.Min.IsFinite && bounds.Max.IsFinite)
                        box = bounds;
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    // A missing bound does not exclude the face from the exact query.
                }
                boxes[i] = new(id, box);
            }
            return boxes;
        }
    }

    private static double LimitByVertexSpacing(Brep body, double capture, double tolerance, CancellationToken cancellationToken)
    {
        var points = body.Vertices.ToArray().Select(vertex => vertex.Point).OrderBy(point => point.X).ToArray();
        for (var i = 1; i < points.Length && capture > tolerance; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = i - 1; j >= 0 && points[i].X - points[j].X < 2 * capture; j--)
            {
                cancellationToken.ThrowIfCancellationRequested();
                capture = Math.Min(capture, Math.Max(tolerance, .5 * points[i].OffsetFrom(points[j]).Length));
                if (capture == tolerance)
                    break;
            }
        }
        return capture;
    }

    private sealed record FaceBounds(BrepFaceId Id, Bounds3d? Box);
}
