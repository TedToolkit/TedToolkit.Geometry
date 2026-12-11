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
        CancellationToken cancellationToken, bool distinguishTerminalTouches = false)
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
                    var overlaps = first.Curve.FindCoincidentSpans(second.Curve, first.Domain, second.Domain, tolerance);
                    HashSet<SplineCurveOverlap>? terminalTouches = null;
                    foreach (var overlap in overlaps)
                    {
                        if (IsPointSizedSpan(first.Curve, overlap.FirstParameters, tolerance) ||
                            IsPointSizedSpan(second.Curve, new(overlap.SecondStartParameter, overlap.SecondEndParameter), tolerance))
                            continue;
                        if (distinguishTerminalTouches)
                        {
                            terminalTouches ??= FindSharedTerminalTouches(first, second, overlaps, tolerance, cancellationToken);
                            if (terminalTouches.Contains(overlap))
                                continue;
                        }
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

    private HashSet<SplineCurveOverlap> FindSharedTerminalTouches(BoundaryCurve first, BoundaryCurve second, SplineCurveOverlap[] overlaps,
        double tolerance, CancellationToken cancellationToken)
    {
        var touches = new HashSet<SplineCurveOverlap>();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return touches;
        var a = GetEdge(first.Id);
        var b = GetEdge(second.Id);
        if (a.Curve is not BSplineCurve || b.Curve is not BSplineCurve ||
            a.StartVertex is not { } a0 || a.EndVertex is not { } a1 || a0 == a1 ||
            b.StartVertex is not { } b0 || b.EndVertex is not { } b1 || b0 == b1)
            return touches;
        var aStarts = a0 == b0 || a0 == b1;
        var aEnds = a1 == b0 || a1 == b1;
        if (aStarts == aEnds)
            return touches;
        var bStarts = (aStarts ? a0 : a1) == b0;
        var atA = aStarts ? first.Domain.Min : first.Domain.Max;
        var atB = bStarts ? second.Domain.Min : second.Domain.Max;
        if (!overlaps.Any(o => aStarts ? o.FirstParameters.Min == atA && o.SecondStartParameter == atB
                : o.FirstParameters.Max == atA && o.SecondEndParameter == atB))
            return touches;

        try
        {
            // Native Face 34 requires two distinct whole-edge endpoint drops for an open pair.
            // Internal Bézier span ends can bound a tolerance tube beside one shared vertex.
            if (!TryReadTerminal(first, aStarts, out var sharedA) || !TryReadTerminal(first, !aStarts, out var farA) ||
                !TryReadTerminal(second, bStarts, out var sharedB) || !TryReadTerminal(second, !bStarts, out var farB) ||
                !((sharedA - sharedB).ScaledLength().High < tolerance) ||
                !((farA - sharedA).ScaledLength().Low > tolerance) || !((farB - sharedB).ScaledLength().Low > tolerance) ||
                !CurveProximity.HasOpenBoundaryTangentCone(first.Curve, first.Domain, cancellationToken) ||
                !CurveProximity.HasOpenBoundaryTangentCone(second.Curve, second.Domain, cancellationToken) ||
                !SnapsToSharedTerminal(first, aStarts, second, atB, tolerance) ||
                !SnapsToSharedTerminal(second, bStarts, first, atA, tolerance) ||
                !ProvePointApart(farA, second.Curve, second.Domain, tolerance, cancellationToken) ||
                !ProvePointApart(farB, first.Curve, first.Domain, tolerance, cancellationToken))
                return touches;

            // A single terminal tolerance band can cross Bézier knots. Both curve clocks
            // must continue from the last certified pair, with a fresh departure proof on each span.
            var ordered = aStarts ? overlaps.OrderBy(o => o.FirstParameters.Min) : overlaps.OrderByDescending(o => o.FirstParameters.Max);
            foreach (var overlap in ordered)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (startA, endA) = aStarts ? (overlap.FirstParameters.Min, overlap.FirstParameters.Max) :
                    (overlap.FirstParameters.Max, overlap.FirstParameters.Min);
                var (startB, endB) = aStarts ? (overlap.SecondStartParameter, overlap.SecondEndParameter) :
                    (overlap.SecondEndParameter, overlap.SecondStartParameter);
                if (startA != atA || startB != atB || !(bStarts ? endB > startB : endB < startB))
                    continue;
                if (!ProveAnalyticDeparture(first.Curve, overlap.FirstParameters, second.Curve, new(startB, endB), cancellationToken))
                    break;
                touches.Add(overlap);
                atA = endA;
                atB = endB;
            }
            return touches;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return touches;
        }

        static bool TryReadTerminal(BoundaryCurve edge, bool start, out RoundedVector3d point) =>
            CertifiedCurveSegments.TryGetPoint(edge.Curve, start ? edge.Domain.Min : edge.Domain.Max,
                start ? SplineKnotSide.Right : SplineKnotSide.Left, out point);

        static bool SnapsToSharedTerminal(BoundaryCurve source, bool start, BoundaryCurve target, double expected,
            double zone)
        {
            var side = start ? SplineKnotSide.Right : SplineKnotSide.Left;
            var (point, derivative) = source.Curve.EvaluateWithDerivative(start ? source.Domain.Min : source.Domain.Max, side);
            if (!derivative.TryNormalizeDirection(out var direction))
                return false;
            var inward = start ? direction : direction.Scale(-1);
            var drop = target.Curve.DropPoint(point, new(CurvePointQuery.Intersect, zone, InwardDirection: inward), target.Domain);
            return drop.Solution is { IsRange: false } foot && foot.Parameters.Min == expected && foot.Distance < zone;
        }
    }

    private static bool ProveAnalyticDeparture(BSplineCurve first, ParameterInterval firstSpan,
        BSplineCurve second, ParameterInterval secondSpan, CancellationToken cancellationToken)
    {
        if (!IsOneKnotSpan(first, firstSpan) || !IsOneKnotSpan(second, secondSpan) ||
            !CurveProximity.TryReadCommonBoundaryAxis(first, firstSpan, second, secondSpan, cancellationToken, out var axis))
            return false;

        // Each knot span is an analytic graph along this axis. A separated point at a common
        // longitudinal station rules out an identical open subarc anywhere in the two spans.
        var direction = new RoundedVector3d(axis);
        return SeparatesAtMiddle(first, firstSpan, second, secondSpan) || SeparatesAtMiddle(second, secondSpan, first, firstSpan);

        bool SeparatesAtMiddle(BSplineCurve source, ParameterInterval range, BSplineCurve other, ParameterInterval target)
        {
            var mid = range.Midpoint;
            if (!(range.Min < mid && mid < range.Max) ||
                !CertifiedCurveSegments.TryGetPoint(source, mid, SplineKnotSide.Right, out var point) ||
                !CertifiedCurveSegments.TryGetPoint(other, target.Min, SplineKnotSide.Right, out var start) ||
                !CertifiedCurveSegments.TryGetPoint(other, target.Max, SplineKnotSide.Left, out var end))
                return false;
            var alongStart = (point - start).Dot(direction);
            var alongEnd = (point - end).Dot(direction);
            if (!(alongStart.Low > 0 && alongEnd.High < 0) && !(alongStart.High < 0 && alongEnd.Low > 0))
                return false;
            var modelScale = Math.Max(point.X.Magnitude, Math.Max(point.Y.Magnitude, point.Z.Magnitude));
            var roundoff = CertifiedGeometry.Gamma(256) * (1 + modelScale);
            return ProvePointApart(point, other, target, roundoff, cancellationToken);
        }

        static bool IsOneKnotSpan(BSplineCurve curve, ParameterInterval window)
        {
            if (!(window.Length > 0))
                return false;
            foreach (var knot in curve.Knots)
                if (window.Min < knot && knot < window.Max)
                    return false;
            return true;
        }
    }

    private static bool ProvePointApart(RoundedVector3d point, BSplineCurve target, ParameterInterval targetWindow,
        double tolerance, CancellationToken cancellationToken)
    {
        const int maximumBoxes = 128;
        var pending = new Stack<ParameterInterval>();
        pending.Push(targetWindow);
        for (var visited = 0; pending.TryPop(out var range); visited++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (visited >= maximumBoxes || !target.TryGetCertifiedPieceBounds(range, out var bounds))
                return false;
            var gap = new RoundedVector3d(AxisGap(point.X, bounds.Min.X, bounds.Max.X),
                AxisGap(point.Y, bounds.Min.Y, bounds.Max.Y), AxisGap(point.Z, bounds.Min.Z, bounds.Max.Z));
            if (gap.ScaledLength().Low > tolerance)
                continue;
            var middle = range.Midpoint;
            if (!(range.Min < middle && middle < range.Max))
                return false;
            pending.Push(new(range.Min, middle));
            pending.Push(new(middle, range.Max));
        }
        return true;

        static RoundedInterval AxisGap(RoundedInterval axis, double min, double max) =>
            axis.High < min ? ((RoundedInterval)min).TightSubtract(axis) : axis.Low > max ? axis.TightSubtract(max) : default;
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
