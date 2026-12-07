// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts face tests 32–34 in topology/face/assert_tests.rs and validation/assert_valid/face.rs.

namespace TedToolkit.Geometry;

/// <summary>Coincidence findings on the model-space boundary of one face.</summary>
/// <param name="CoincidentVertices">The first pair closer than the effective zero of 10⁻¹² model units.</param>
/// <param name="OverlappingEdges">The first pair with a coincident span larger than a point at the edge tolerance.</param>
/// <param name="HasUnmeasuredEdges">Whether a curve definition or candidate pair could not be measured.</param>
public readonly record struct BrepFaceBoundaryCoincidence((BrepVertexId First, BrepVertexId Second)? CoincidentVertices,
    (BrepEdgeId First, BrepEdgeId Second)? OverlappingEdges, bool HasUnmeasuredEdges);

public sealed partial class Brep
{
    /// <summary>Checks the vertices and spatial edge curves of a face for coincidence.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the entity and candidate scans.</param>
    /// <returns>The first vertex pair and the first edge overlap in boundary order, when found.</returns>
    /// <remarks>Each loop contributes its distinct vertices and edges in traversal order. The edge test uses the
    /// larger tolerance of the two edges and discards spans smaller than that tolerance on either curve.
    /// Edges without an available bounded spline representation can make the result incomplete.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepFaceBoundaryCoincidence CheckFaceBoundaryCoincidence(BrepFaceId face, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        var vertices = FindCoincidentBoundaryVertices(entity, firstOnly: true, cancellationToken);
        var (edges, unmeasured) = FindOverlappingFaceEdges(GetFaceEdgeIds(face), cancellationToken);
        return new(vertices.Count == 0 ? null : vertices[0], edges, unmeasured);
    }

    private List<(BrepVertexId Survivor, BrepVertexId Partner)> FindCoincidentBoundaryVertices(BrepFace face, bool firstOnly,
        CancellationToken cancellationToken)
    {
        const double effectiveZero = 1e-12;
        var vertices = new List<BoundaryVertex>();
        var seen = new HashSet<BrepVertexId>();
        foreach (var loopId in face.Loops)
        {
            var loop = GetLoop(loopId);
            seen.Clear();
            if (loop.Vertex is { } vertex)
                AddVertex(vertex);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = ReadDirectedLoopTrim(loop, i, face.FirstSideIsReversed);
                if (trim.Edge is { } id)
                {
                    var edge = GetEdge(id);
                    if ((trim.IsReversed ? edge.EndVertex : edge.StartVertex) is { } start)
                        AddVertex(start);
                }
                else if (trim.SingularVertex is { } pole)
                    AddVertex(pole);
            }
        }
        if (vertices.Count < 2)
            return [];

        var index = new ValidationSpatialIndex(vertices.Select(vertex => (Bounds3d?)new Bounds3d(vertex.Point)).ToArray(),
            cancellationToken);
        var pairs = new List<(BrepVertexId Survivor, BrepVertexId Partner)>();
        var partners = new HashSet<BrepVertexId>();
        foreach (var vertex in vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (partners.Contains(vertex.Id))
                continue;
            foreach (var candidate in index.NearPoint(vertex.Point, effectiveZero))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (candidate <= vertex.Order)
                    continue;
                var other = vertices[candidate];
                if (!(other.Point.OffsetFrom(vertex.Point).LengthSquared < effectiveZero * effectiveZero))
                    continue;
                pairs.Add((vertex.Id, other.Id));
                if (firstOnly)
                    return pairs;
                partners.Add(other.Id);
            }
        }
        return pairs;

        void AddVertex(BrepVertexId id)
        {
            if (!seen.Add(id))
                return;
            var point = GetVertex(id).Point;
            vertices.Add(new(id, vertices.Count, point));
        }
    }

    private ((BrepEdgeId, BrepEdgeId)? Overlap, bool Unmeasured) FindOverlappingFaceEdges(ReadOnlySpan<BrepEdgeId> ids,
        CancellationToken cancellationToken)
    {
        var edges = new List<BoundaryCurve>(ids.Length);
        var maximumTolerance = 0d;
        var unmeasured = false;
        foreach (var id in ids)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            try
            {
                var spline = ExactBoundarySpline(edge);
                if (spline is null)
                {
                    unmeasured = true;
                    continue;
                }
                var domain = new ParameterInterval(spline.DomainStart, spline.DomainEnd);
                Bounds3d? box = spline.TryGetCertifiedPieceBounds(domain, out var enclosed) ? enclosed : null;
                var candidate = new BoundaryCurve(id, spline, domain, edge.Tolerance, box);
                edges.Add(candidate);
                maximumTolerance = Math.Max(maximumTolerance, edge.Tolerance);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                unmeasured = true;
            }
        }
        if (edges.Count < 2)
            return (null, unmeasured);

        var index = new ValidationSpatialIndex(edges.Select(edge => edge.Bounds).ToArray(), cancellationToken);
        for (var i = 0; i < edges.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var first = edges[i];
            var candidates = first.Bounds is { } box ? index.Overlapping(box, maximumTolerance) : index.AllCandidates();
            foreach (var candidate in candidates)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (candidate <= i)
                    continue;
                var second = edges[candidate];
                var tolerance = Math.Max(first.Tolerance, second.Tolerance);
                try
                {
                    foreach (var overlap in first.Curve.FindCoincidentSpans(second.Curve, first.Domain, second.Domain, tolerance))
                    {
                        if (!IsPointSizedSpan(first.Curve, overlap.FirstParameters, tolerance) &&
                            !IsPointSizedSpan(second.Curve, new(overlap.SecondStartParameter, overlap.SecondEndParameter), tolerance))
                            return ((first.Id, second.Id), unmeasured);
                    }
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    unmeasured = true;
                }
            }
        }
        return (null, unmeasured);
    }

    private static BSplineCurve? ExactBoundarySpline(BrepEdge edge) => edge.Curve switch
    {
        Line3d or LineSegment3d or Polyline3d or BSplineCurve or Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d
            => BrepCurveGeometry.ToBoundedSpline(edge, 0),
        HomogeneousBSplineCurve spline => spline.Extract(edge.Interval).ToFiniteCartesianSpline(),
        Parabola3d parabola => parabola.WithDomain(edge.Interval).ToBSplineCurve(),
        Hyperbola3d hyperbola => hyperbola.WithDomain(edge.Interval).ToBSplineCurve(),
        _ => null,
    };

    private static bool IsPointSizedSpan(BSplineCurve curve, ParameterInterval span, double tolerance)
    {
        if (curve.Evaluate(span.Max).OffsetFrom(curve.Evaluate(span.Min)).Length >= tolerance)
            return false;
        if (curve.TryGetCertifiedPieceBounds(span, out var bounds) && bounds.Size.Length < tolerance)
            return true;
        return curve.Extract(span).GetEdgeExtremumBounds(span, includeNativeKnots: true).Size.Length < tolerance;
    }

    private sealed record BoundaryVertex(BrepVertexId Id, int Order, Point3d Point);
    private sealed record BoundaryCurve(BrepEdgeId Id, BSplineCurve Curve, ParameterInterval Domain,
        double Tolerance, Bounds3d? Bounds);
}
