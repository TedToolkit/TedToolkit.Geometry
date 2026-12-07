// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/face/assert_tests.rs::has_coincident_edges and curve/curve/p6.rs::global_coincidence_checker.

namespace TedToolkit.Geometry;

/// <summary>Represents the survivor and partner pairs found on a face boundary.</summary>
/// <param name="VertexPairs">Pairs closer than 10⁻¹² model units, in boundary order.</param>
/// <param name="EdgePairs">Pairs that pass the endpoint and spatial curve coincidence checks, in boundary order.</param>
/// <param name="HasUnmeasuredEdges">Whether a candidate pair could not be measured.</param>
public readonly record struct BrepFaceBoundaryPairing((BrepVertexId Survivor, BrepVertexId Partner)[] VertexPairs,
    (BrepEdgeId Survivor, BrepEdgeId Partner)[] EdgePairs, bool HasUnmeasuredEdges);

public sealed partial class Brep
{
    /// <summary>Returns the ordered coincidence pairs used to identify redundant boundary vertices and edges.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the boundary and pair scans.</param>
    /// <returns>Caller-owned arrays of vertex and edge pairs and the measurement status.</returns>
    /// <remarks>An entity previously reported as a partner is skipped as a survivor. An edge candidate must
    /// share or pair both endpoints in either direction. Its bounded spatial curves are compared at the sum
    /// of their zone tolerances. The query leaves the body unchanged.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepFaceBoundaryPairing CheckFaceBoundaryPairing(BrepFaceId face, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        return CheckFaceBoundaryPairing(entity, GetFaceEdgeIds(face), stopAtFirstEdge: false, cancellationToken);
    }

    private BrepFaceBoundaryPairing CheckFaceBoundaryPairing(BrepFace entity, BrepEdgeId[] edges, bool stopAtFirstEdge,
        CancellationToken cancellationToken)
    {
        var vertexPairs = FindCoincidentBoundaryVertices(entity, firstOnly: false, cancellationToken);
        var firstSurvivor = new Dictionary<BrepVertexId, BrepVertexId>();
        foreach (var (survivor, partner) in vertexPairs)
            firstSurvivor.TryAdd(partner, survivor);
        var vertexPartners = vertexPairs.ToLookup(pair => pair.Survivor, pair => pair.Partner);

        var entities = Array.ConvertAll(edges, GetEdge);
        var startingAt = Enumerable.Range(0, edges.Length).ToLookup(i => entities[i].StartVertex?.Index ?? -1);
        var splines = new Dictionary<BrepEdgeId, BSplineCurve?>();
        var partners = new HashSet<BrepEdgeId>();
        var edgePairs = new List<(BrepEdgeId Survivor, BrepEdgeId Partner)>();
        var unmeasured = false;
        for (var i = 0; i < edges.Length - 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var first = edges[i];
            if (partners.Contains(first))
                continue;
            var starts = EndpointGroup(entities[i].StartVertex);
            var ends = EndpointGroup(entities[i].EndVertex);
            var candidates = starts.Concat(ends).SelectMany(vertex => startingAt[vertex?.Index ?? -1])
                .Where(j => j > i).Distinct().Order();
            foreach (var j in candidates)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var other = entities[j];
                if (!(starts.Contains(other.StartVertex) && ends.Contains(other.EndVertex)) &&
                    !(ends.Contains(other.StartVertex) && starts.Contains(other.EndVertex)))
                    continue;
                var second = edges[j];
                var a = ReadSpline(first, entities[i]);
                var b = ReadSpline(second, other);
                var tolerance = entities[i].Tolerance + other.Tolerance;
                if (a is null || b is null || !double.IsFinite(tolerance))
                {
                    unmeasured = true;
                    continue;
                }
                try
                {
                    if (AreEndpointMatchedCurvesCoincident(a, b, tolerance))
                    {
                        if (stopAtFirstEdge)
                            return new(vertexPairs.ToArray(), [(first, second)], unmeasured);
                        edgePairs.Add((first, second));
                        partners.Add(second);
                    }
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    unmeasured = true;
                }
            }
        }
        return new(vertexPairs.ToArray(), edgePairs.ToArray(), unmeasured);

        HashSet<BrepVertexId?> EndpointGroup(BrepVertexId? vertex)
        {
            var group = new HashSet<BrepVertexId?> { vertex };
            if (vertex is not { } id)
                return group;
            var survivor = firstSurvivor.GetValueOrDefault(id, id);
            group.Add(survivor);
            foreach (var partner in vertexPartners[survivor])
                group.Add(partner);
            return group;
        }

        BSplineCurve? ReadSpline(BrepEdgeId id, BrepEdge edge)
        {
            if (splines.TryGetValue(id, out var spline))
                return spline;
            try
            {
                spline = ExactBoundarySpline(edge);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                spline = null;
            }
            splines.Add(id, spline);
            return spline;
        }
    }

    private static bool AreEndpointMatchedCurvesCoincident(BSplineCurve first, BSplineCurve second, double tolerance)
    {
        var a = new ParameterInterval(first.DomainStart, first.DomainEnd);
        var b = new ParameterInterval(second.DomainStart, second.DomainEnd);
        // The native caller accepts the no-additional-work result for degenerate or disjoint modeled curves.
        if (IsPointSizedSpan(first, a, tolerance * .5) || IsPointSizedSpan(second, b, tolerance * .5) ||
            (first.TryGetCertifiedPieceBounds(a, out var firstBounds) && second.TryGetCertifiedPieceBounds(b, out var secondBounds) &&
             firstBounds.IsDisjointFrom(secondBounds, tolerance)))
            return true;

        var spans = BSplineCurve.JoinContinuousOverlaps(first.FindCoincidentSpans(second, a, b, tolerance), first, second);
        if (spans.Length == 0)
            return false;

        var (a0, da0) = first.EvaluateWithDerivative(a.Min);
        var (a1, da1) = first.EvaluateWithDerivative(a.Max, SplineKnotSide.Left);
        var (b0, db0) = second.EvaluateWithDerivative(b.Min);
        var (b1, db1) = second.EvaluateWithDerivative(b.Max, SplineKnotSide.Left);
        var firstClosed = a0.OffsetFrom(a1).Length <= tolerance;
        var secondClosed = b0.OffsetFrom(b1).Length <= tolerance;
        var ranged = 0;
        foreach (var span in spans)
        {
            var u = span.FirstParameters;
            var v = new ParameterInterval(span.SecondStartParameter, span.SecondEndParameter);
            if (Covers(a, u, da0.Length, da1.Length, tolerance) || Covers(b, v, db0.Length, db1.Length, tolerance))
                return true;
            if (firstClosed || secondClosed || ((AtBoundary(a, u.Min) || AtBoundary(b, span.SecondStartParameter)) &&
                (AtBoundary(a, u.Max) || AtBoundary(b, span.SecondEndParameter))))
                ranged++;
        }

        // Opposing inward tangents identify isolated endpoint contacts in the native open-curve check.
        var intoA = da1.Scale(-1);
        var intoB = db1.Scale(-1);
        return ranged is 1 or 2 && (firstClosed || secondClosed ||
            (!Opposes(a0, da0, b0, db0, tolerance) && !Opposes(a0, da0, b1, intoB, tolerance) &&
             !Opposes(a1, intoA, b0, db0, tolerance) && !Opposes(a1, intoA, b1, intoB, tolerance)));

        static bool Covers(ParameterInterval domain, ParameterInterval span, double startSpeed, double endSpeed, double limit) =>
            (span.Min == domain.Min || (span.Min - domain.Min) * startSpeed < limit) &&
            (span.Max == domain.Max || (domain.Max - span.Max) * endSpeed < limit);

        static bool AtBoundary(ParameterInterval span, double parameter) =>
            Math.Min(Math.Abs(parameter - span.Min), Math.Abs(parameter - span.Max)) <= 1e-12 * (1 + Math.Abs(parameter));

        static bool Opposes(Point3d a, Vector3d u, Point3d b, Vector3d v, double limit) =>
            a.OffsetFrom(b).Length < limit && u.Dot(v) < 0;
    }
}
