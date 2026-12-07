// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the vertex ball and edge tube checks in topology/brep/validation/pointers.rs.

namespace TedToolkit.Geometry;

/// <summary>The result of checking a topological tolerance against unrelated geometry.</summary>
public enum BrepClearanceStatus
{
    /// <summary>The query is separated from every unrelated entity by at least its radius.</summary>
    Clear,
    /// <summary>A point or pair of points is certified strictly within the radius.</summary>
    Contact,
    /// <summary>The available enclosures could not prove separation or contact.</summary>
    Inconclusive,
}

/// <summary>The outcome and first relevant obstacle of a tolerance clearance query.</summary>
/// <param name="Status">Whether clearance or contact is proved.</param>
/// <param name="Face">The obstacle face, when reported.</param>
/// <param name="Edge">The obstacle edge, when reported.</param>
/// <param name="WitnessDistanceUpperBound">An upper bound on the distance of a contact witness, when proved.</param>
public readonly record struct BrepClearanceResult(BrepClearanceStatus Status, BrepFaceId? Face = null,
    BrepEdgeId? Edge = null, double? WitnessDistanceUpperBound = null);

public sealed partial class Brep
{
    private const int VertexClearanceBoxLimit = 512;
    private const int EdgeClearancePairLimit = 2048;

    /// <summary>Checks whether a vertex's stored tolerance ball can reach unrelated edges or faces.</summary>
    /// <param name="vertex">The vertex in this body.</param>
    /// <param name="cancellationToken">Cancels the candidate and subdivision searches.</param>
    /// <returns>A clearance decision and, for a nonclear result, the obstacle.</returns>
    /// <remarks>Incident topology and certified contacts at adjacent curve ends are exempt.
    /// Adjacency uses the fixed edge and face tolerances.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The vertex ID is outside this body.</exception>
    /// <exception cref="OperationCanceledException">The evaluation was canceled.</exception>
    public BrepClearanceResult GetVertexClearance(BrepVertexId vertex, CancellationToken cancellationToken = default)
    {
        if ((uint)vertex.Index >= _vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        cancellationToken.ThrowIfCancellationRequested();
        var data = _vertices[vertex.Index];
        if (data.Tolerance == 0)
            return default;
        var localEdges = new HashSet<BrepEdgeId>();
        var anchors = new List<(RoundedVector3d Point, double Zone)>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex != vertex && edge.EndVertex != vertex)
                continue;
            localEdges.Add(new(i));
            if (edge.StartVertex == vertex)
                AddAnchor(edge, edge.Interval.Min, SplineKnotSide.Right, anchors);
            if (edge.EndVertex == vertex)
                AddAnchor(edge, edge.Interval.Max, SplineKnotSide.Left, anchors);
        }
        if (anchors.Count == 0)
            anchors.Add((new(data.Point), Tolerance));

        // Build the geometric star using fixed end points. The query radius plays no role in this exemption.
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (localEdges.Contains(id))
                continue;
            var edge = _edges[i];
            foreach (var anchor in anchors)
            {
                if (MatchesEndpoint(anchor.Point, edge, edge.Interval.Min, SplineKnotSide.Right) ||
                    MatchesEndpoint(anchor.Point, edge, edge.Interval.Max, SplineKnotSide.Left) ||
                    MatchesAnchor(anchor, ClearancePiece.OnCurve(edge), edge.Tolerance, cancellationToken))
                {
                    localEdges.Add(id);
                    break;
                }
            }
        }

        var firstUnknown = default(BrepClearanceResult);
        var point = ClearancePiece.AtPoint(new(data.Point));
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            var (faceVertices, faceEdges) = GetFaceBoundary(face);
            if (faceVertices.Contains(vertex) || faceEdges.Any(localEdges.Contains))
                continue;
            var support = ReadClearanceFace(face);
            if (anchors.Any(anchor => MatchesAnchor(anchor, support, Tolerance, cancellationToken)) ||
                HasAdjacentPointLoop(face, anchors))
                continue;
            var (status, witness) = ClearanceSearch.Compare(point, support, data.Tolerance, Tolerance,
                VertexClearanceBoxLimit, cancellationToken);
            if (status == BrepClearanceStatus.Contact)
                return new(status, Face: new(i), WitnessDistanceUpperBound: witness);
            if (status == BrepClearanceStatus.Inconclusive && firstUnknown.Status == BrepClearanceStatus.Clear)
                firstUnknown = new(status, Face: new(i));
        }
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (localEdges.Contains(id))
                continue;
            var edge = _edges[i];
            var (status, witness) = ClearanceSearch.Compare(point, ClearancePiece.OnCurve(edge), data.Tolerance,
                edge.Tolerance, VertexClearanceBoxLimit, cancellationToken);
            if (status == BrepClearanceStatus.Contact)
                return new(status, Edge: id, WitnessDistanceUpperBound: witness);
            if (status == BrepClearanceStatus.Inconclusive && firstUnknown.Status == BrepClearanceStatus.Clear)
                firstUnknown = new(status, Edge: id);
        }
        return firstUnknown;
    }

    /// <summary>Checks whether an edge's stored tolerance tube can reach unrelated edges or faces.</summary>
    /// <param name="edge">The edge in this body.</param>
    /// <param name="cancellationToken">Cancels the candidate and subdivision searches.</param>
    /// <returns>A clearance decision and, for a nonclear result, the obstacle.</returns>
    /// <remarks>Faces and edges that share the source edge or either endpoint are exempt.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside this body.</exception>
    /// <exception cref="OperationCanceledException">The evaluation was canceled.</exception>
    public BrepClearanceResult GetEdgeClearance(BrepEdgeId edge, CancellationToken cancellationToken = default)
    {
        if ((uint)edge.Index >= _edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        cancellationToken.ThrowIfCancellationRequested();
        var data = _edges[edge.Index];
        if (data.Tolerance == 0)
            return default;

        var firstUnknown = default(BrepClearanceResult);
        var source = ClearancePiece.OnCurve(data);
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            var (faceVertices, faceEdges) = GetFaceBoundary(face);
            if (faceEdges.Contains(edge) || faceVertices.Any(v => IsEndpoint(v)))
                continue;
            var (status, witness) = ClearanceSearch.Compare(source, ReadClearanceFace(face), data.Tolerance,
                Tolerance, EdgeClearancePairLimit, cancellationToken);
            if (status == BrepClearanceStatus.Contact)
                return new(status, Face: new(i), WitnessDistanceUpperBound: witness);
            if (status == BrepClearanceStatus.Inconclusive && firstUnknown.Status == BrepClearanceStatus.Clear)
                firstUnknown = new(status, Face: new(i));
        }
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            var other = _edges[i];
            if (id == edge || IsEndpoint(other.StartVertex) || IsEndpoint(other.EndVertex))
                continue;
            var (status, witness) = ClearanceSearch.Compare(source, ClearancePiece.OnCurve(other), data.Tolerance,
                other.Tolerance, EdgeClearancePairLimit, cancellationToken);
            if (status == BrepClearanceStatus.Contact)
                return new(status, Edge: id, WitnessDistanceUpperBound: witness);
            if (status == BrepClearanceStatus.Inconclusive && firstUnknown.Status == BrepClearanceStatus.Clear)
                firstUnknown = new(status, Edge: id);
        }
        return firstUnknown;

        bool IsEndpoint(BrepVertexId? v) => v.HasValue && (v == data.StartVertex || v == data.EndVertex);
    }

    private ClearancePiece ReadClearanceFace(BrepFace face)
    {
        var surface = new BrepFaceSurface3d(face);
        var trims = CertifiedFaceTrims.TryCreate(this, face);
        return ClearancePiece.OnFace(surface, trims, face.Loops.IsEmpty || trims?.CoversRectangle(surface.Domain) == true);
    }

    private static void AddAnchor(BrepEdge edge, double parameter, SplineKnotSide side,
        List<(RoundedVector3d Point, double Zone)> anchors)
    {
        if (ClearanceSearch.TryGetCurvePoint(edge.Curve, parameter, side, out var point))
            anchors.Add((point, edge.Tolerance));
    }

    private static bool MatchesEndpoint(RoundedVector3d anchor, BrepEdge edge, double parameter, SplineKnotSide side) =>
        anchor.IsPoint && ClearanceSearch.TryGetCurvePoint(edge.Curve, parameter, side, out var point) && point == anchor;

    private static bool MatchesAnchor((RoundedVector3d Point, double Zone) anchor, ClearancePiece obstacle, double zone,
        CancellationToken cancellationToken)
    {
        var limit = ((RoundedInterval)anchor.Zone + zone).Low;
        return limit > 0 && ClearanceSearch.Compare(ClearancePiece.AtPoint(anchor.Point), obstacle, limit, 0,
            VertexClearanceBoxLimit, cancellationToken).Status == BrepClearanceStatus.Contact;
    }

    private bool HasAdjacentPointLoop(BrepFace face, List<(RoundedVector3d Point, double Zone)> anchors)
    {
        foreach (var id in face.Loops)
        {
            if (GetLoop(id).Vertex is not { } vertex)
                continue;
            var point = new RoundedVector3d(GetVertex(vertex).Point);
            foreach (var anchor in anchors)
            {
                var distance = (point - anchor.Point).Length().High;
                if (point == anchor.Point || distance < ((RoundedInterval)Tolerance + anchor.Zone).Low)
                    return true;
            }
        }
        return false;
    }
}
