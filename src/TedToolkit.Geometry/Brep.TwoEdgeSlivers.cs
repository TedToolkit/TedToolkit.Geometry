// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts collapse_coincident_two_edge_faces in heal/tolerance_defects.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies the condition that kept a two-edge face in the body.</summary>
public enum BrepTwoEdgeFaceRefusalKind
{
    /// <summary>The removed edge's tolerance exceeds the retained edge's tolerance.</summary>
    WouldGrowTolerance,
    /// <summary>Coincidence within the retained edge's tolerance could not be certified.</summary>
    NotCoincident,
    /// <summary>A required trim could not be certified on its face.</summary>
    FaceSupport,
    /// <summary>The two trims could not be proved to enclose zero area.</summary>
    LoopArea,
    /// <summary>The outside edge uses could not be joined while preserving the topology.</summary>
    Topology,
}

/// <summary>Reports a removed face and the edge that takes over its neighboring face use.</summary>
/// <param name="Face">The removed face in the input snapshot.</param>
/// <param name="RetainedEdge">The retained edge in the input snapshot.</param>
/// <param name="RemovedEdge">The removed edge in the input snapshot.</param>
/// <param name="CoincidenceBound">The certified distance between the two edge curves in model units.</param>
public readonly record struct BrepTwoEdgeFaceCollapse(BrepFaceId Face, BrepEdgeId RetainedEdge, BrepEdgeId RemovedEdge,
    double CoincidenceBound);

/// <summary>Reports why a candidate face was kept.</summary>
/// <param name="Face">The candidate face in the input snapshot.</param>
/// <param name="Kind">The failed condition.</param>
/// <param name="Bound">The failed bound in model units, when available.</param>
public readonly record struct BrepTwoEdgeFaceRefusal(BrepFaceId Face, BrepTwoEdgeFaceRefusalKind Kind, double? Bound = null);

/// <summary>The body and evidence from collapsing two-edge slivers.</summary>
/// <param name="Body">The output snapshot, or the input if no face was collapsed.</param>
/// <param name="Collapses">The accepted edits in application order, identified in the input snapshot.</param>
/// <param name="Refusals">The last refusal for each surviving candidate, identified in the input snapshot.</param>
public sealed record BrepTwoEdgeFaceResult(Brep Body, IReadOnlyList<BrepTwoEdgeFaceCollapse> Collapses,
    IReadOnlyList<BrepTwoEdgeFaceRefusal> Refusals);

public sealed partial class Brep
{
    /// <summary>Removes certified zero-area faces bounded by two coincident edges and joins their neighbors.</summary>
    /// <param name="cancellationToken">Cancels face discovery, certification and editing.</param>
    /// <returns>A candidate snapshot and the accepted edits and refusals.</returns>
    /// <remarks>The edge from the first natural trim is retained with its original tolerance.
    /// The two outer face uses must form a manifold edge after the join. Neighboring candidates
    /// are read again after each pass.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepTwoEdgeFaceResult CollapseCoincidentTwoEdgeFaces(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var order = new ToleranceRepairOrder(this);
        var body = this;
        var collapses = new List<BrepTwoEdgeFaceCollapse>();
        var refusals = new SortedDictionary<int, BrepTwoEdgeFaceRefusal>();
        while (true)
        {
            var next = body.CollapseTwoEdgeFacesPass(order, collapses, refusals, cancellationToken);
            if (ReferenceEquals(body, next))
                return new(body, collapses.AsReadOnly(), Array.AsReadOnly(refusals.Values.ToArray()));
            body = next;
        }
    }

    private Brep CollapseTwoEdgeFacesPass(ToleranceRepairOrder order, List<BrepTwoEdgeFaceCollapse> collapses,
        SortedDictionary<int, BrepTwoEdgeFaceRefusal> refusals, CancellationToken cancellationToken)
    {
        refusals.Clear();
        var body = this;
        var affectedEdges = new HashSet<int>();
        var affectedFaces = new HashSet<BrepFaceId>();
        for (var index = 0; index < order.Faces.Count;)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(index);
            if (!body.TryReadTwoEdgeFace(id, out var retained, out var removed, out var reversed))
            {
                index++;
                continue;
            }
            var source = order.Faces[index];
            var keptEdge = order.Edges[retained.Index];
            var removedEdge = order.Edges[removed.Index];
            BrepFaceId? neighbor = body.TrySplitSliverUses(removed, id, out _, out var outside)
                ? order.Faces[outside.Face.Index] : null;
            // A later round rechecks nearby candidates against the edges left by this round.
            if (affectedEdges.Contains(keptEdge) || affectedEdges.Contains(removedEdge) || affectedFaces.Contains(source) ||
                (neighbor is { } near && affectedFaces.Contains(near)))
            {
                index++;
                continue;
            }
            var next = body.TryCollapseTwoEdgeFace(id, retained, removed, reversed, out var bound, out var refusal,
                out var edgeMap, out var vertexMap, cancellationToken);
            if (next is null)
            {
                refusals[source.Index] = refusal with { Face = source };
                index++;
                continue;
            }
            collapses.Add(new(source, new(keptEdge), new(removedEdge), bound));
            affectedEdges.Add(keptEdge);
            affectedEdges.Add(removedEdge);
            affectedFaces.Add(source);
            if (neighbor is { } adjacent)
                affectedFaces.Add(adjacent);
            order.Faces.RemoveAt(index);
            order.Remap(edgeMap!, vertexMap!);
            body = next;
        }
        return body;
    }

    private bool TryReadTwoEdgeFace(BrepFaceId id, out BrepEdgeId keep, out BrepEdgeId drop, out bool reversed)
    {
        keep = drop = default;
        reversed = false;
        var face = GetFace(id);
        if (face.Loops.Length != 1 || GetLoop(face.Loops[0]) is not { TrimCount: 2 } loop ||
            loop.GetTrim(0).Edge is not { } first || loop.GetTrim(1).Edge is not { } second || first == second ||
            !TryGetOpenCollapseEnds(GetEdge(first), out var start, out var end) ||
            !TryGetOpenCollapseEnds(GetEdge(second), out var otherStart, out var otherEnd))
            return false;
        reversed = start == otherEnd && end == otherStart;
        if (!reversed && (start != otherStart || end != otherEnd))
            return false;
        keep = first;
        drop = second;
        return true;
    }

    private Brep? TryCollapseTwoEdgeFace(BrepFaceId face, BrepEdgeId keep, BrepEdgeId drop, bool reversed,
        out double bound, out BrepTwoEdgeFaceRefusal refusal, out Dictionary<BrepEdgeId, BrepEdgeId>? edgeMap,
        out Dictionary<BrepVertexId, BrepVertexId>? vertexMap, CancellationToken cancellationToken)
    {
        bound = 0;
        edgeMap = null;
        vertexMap = null;
        var retained = GetEdge(keep);
        var removed = GetEdge(drop);
        var tolerance = retained.Tolerance;
        refusal = new(face, BrepTwoEdgeFaceRefusalKind.WouldGrowTolerance);
        if (!(double.IsFinite(tolerance) && removed.Tolerance <= tolerance))
            return null;

        refusal = new(face, BrepTwoEdgeFaceRefusalKind.NotCoincident);
        try
        {
            var first = ReadSliverSpline(retained);
            var second = ReadSliverSpline(removed);
            if (first is null || second is null)
                return null;
            var aligned = reversed ? second.Reverse() : second;
            bound = BoundSliverCoincidence(first, aligned, cancellationToken);
            if (!(double.IsFinite(bound) && bound <= tolerance))
            {
                refusal = refusal with { Bound = double.IsFinite(bound) ? bound : null };
                return null;
            }
            refusal = new(face, BrepTwoEdgeFaceRefusalKind.Topology);
            if (!TrySplitSliverUses(keep, face, out var onKeep, out var acrossKeep) ||
                !TrySplitSliverUses(drop, face, out var onDrop, out var acrossDrop) ||
                acrossKeep.Face == acrossDrop.Face || acrossKeep.IsUpper == (acrossDrop.IsUpper ^ reversed))
                return null;

            refusal = new(face, BrepTwoEdgeFaceRefusalKind.FaceSupport);
            var keepTrim = TryCertifyReplacementTrim(acrossKeep, first, tolerance / 2, false, out var gap, cancellationToken);
            if (keepTrim is null)
            {
                refusal = refusal with { Bound = gap };
                return null;
            }
            var sharedTrim = TryCertifyReplacementTrim(acrossDrop, first, tolerance / 2, reversed, out gap, cancellationToken);
            if (sharedTrim is null)
            {
                refusal = refusal with { Bound = gap };
                return null;
            }
            var loop = GetLoop(GetFace(face).Loops[0]);
            var dropTrim = loop.GetTrim(onDrop.TrimIndex).ParameterCurve;
            if (reversed)
            {
                var alignedTrim = TryCertifyReplacementTrim(onDrop, aligned, removed.Tolerance / 2, true, out gap, cancellationToken);
                var outerTrim = TryCertifyReplacementTrim(acrossDrop, aligned, removed.Tolerance / 2, true, out var outerGap,
                    cancellationToken);
                if (alignedTrim is null || outerTrim is null)
                {
                    refusal = refusal with { Bound = alignedTrim is null ? gap : outerGap };
                    return null;
                }
                dropTrim = alignedTrim.Value.Curve;
            }
            refusal = new(face, BrepTwoEdgeFaceRefusalKind.LoopArea);
            var keepTrace = ReadSliverTrace(loop.GetTrim(onKeep.TrimIndex).ParameterCurve);
            var dropTrace = ReadSliverTrace(dropTrim);
            // Identical UV traces traversed in opposite directions enclose zero area exactly.
            if (onKeep.IsUpper == (onDrop.IsUpper ^ reversed) || keepTrace is null || dropTrace is null ||
                !SliverTraceBasisMatches(keepTrace, dropTrace) || !keepTrace.ControlPoints.SequenceEqual(dropTrace.ControlPoints))
                return null;

            refusal = new(face, BrepTwoEdgeFaceRefusalKind.Topology);
            var candidate = StitchSliverNeighbors(face, keep, drop, acrossKeep, acrossDrop, reversed,
                keepTrim.Value.Curve, sharedTrim.Value.Curve, out edgeMap, out vertexMap, cancellationToken);
            return candidate._edges.Length == _edges.Length - 1 && candidate._vertices.Length == _vertices.Length &&
                candidate._shells.Length == _shells.Length && candidate.CheckTopology(cancellationToken).Length == 0 &&
                (!IsManifoldSolid || candidate.IsManifoldSolid) ? candidate : null;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }

    private Brep StitchSliverNeighbors(BrepFaceId face, BrepEdgeId keep, BrepEdgeId drop,
        BrepEdgeUseReference acrossKeep, BrepEdgeUseReference acrossDrop, bool reversed, ICurve3d keepTrim,
        ICurve3d sharedTrim, out Dictionary<BrepEdgeId, BrepEdgeId> edgeMap, out Dictionary<BrepVertexId, BrepVertexId> vertexMap,
        CancellationToken cancellationToken)
    {
        var loops = (BrepLoop[])_loops.Clone();
        UpdateTrim(acrossKeep, keepTrim, acrossKeep.IsUpper);
        var newUse = acrossDrop with { IsUpper = acrossDrop.IsUpper ^ reversed };
        UpdateTrim(acrossDrop, sharedTrim, newUse.IsUpper);
        var radial = _authoredRadialUses is null ? new BrepEdgeUseReference[]?[_edges.Length] :
            (BrepEdgeUseReference[]?[])_authoredRadialUses.Clone();
        radial[keep.Index] = [acrossKeep, newUse];
        radial[drop.Index] = null;
        var live = Enumerable.Repeat(true, _faces.Length).ToArray();
        live[face.Index] = false;
        var draft = new Brep(_vertices, _edges, loops, _faces, _shells, _regions, radial, tolerance: Tolerance);
        var compact = BrepStitcher.KeepFaces(draft, live, out edgeMap, out vertexMap, keepRadialOrder: true);
        if (compact._shells.Length == _shells.Length)
            compact = new(compact._vertices, compact._edges, compact._loops, compact._faces, compact._shells, _regions,
                compact._authoredRadialUses, tolerance: Tolerance);
        return compact.ReanchorAuthoredRadialUses(cancellationToken);

        void UpdateTrim(BrepEdgeUseReference use, ICurve3d curve, bool reverse)
        {
            var loop = GetFace(use.Face).Loops[use.LoopIndex].Index;
            var before = loops[loop];
            var trims = new BrepTrim[before.TrimCount];
            for (var i = 0; i < trims.Length; i++)
                trims[i] = before.GetTrim(i);
            trims[use.TrimIndex] = trims[use.TrimIndex] with { Edge = keep, ParameterCurve = curve, IsReversed = reverse };
            loops[loop] = new(trims, before.Vertex);
        }
    }

    private bool TrySplitSliverUses(BrepEdgeId edge, BrepFaceId face, out BrepEdgeUseReference here,
        out BrepEdgeUseReference other)
    {
        here = other = default;
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2)
            return false;
        (here, other) = uses[0].Face == face ? (uses[0], uses[1]) : (uses[1], uses[0]);
        return here.Face == face && other.Face != face;
    }

    private static BSplineCurve? ReadSliverSpline(BrepEdge edge) =>
        BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is { IsClamped: true } curve
            ? curve.Reparameterize(edge.Interval) : null;

    private static BSplineCurve? ReadSliverTrace(ICurve3d curve) =>
        BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd)) is { IsClamped: true } spline
            ? spline : null;

    private static bool SliverTraceBasisMatches(BSplineCurve first, BSplineCurve second) =>
        first.Degree == second.Degree && first.Weights.SequenceEqual(second.Weights) &&
        (first.Knots.SequenceEqual(second.Knots) ||
            (first.ControlPoints.Length == first.Degree + 1 && second.ControlPoints.Length == second.Degree + 1));

    private static bool SliverBasisMatches(BSplineCurve first, BSplineCurve second) =>
        first.Degree == second.Degree && first.Knots.SequenceEqual(second.Knots) && first.Weights.SequenceEqual(second.Weights);

    private static double BoundSliverCoincidence(BSplineCurve first, BSplineCurve second, CancellationToken cancellationToken)
    {
        var a = first.Reparameterize(new(0, 1));
        var b = second.Reparameterize(new(0, 1));
        if (SliverBasisMatches(a, b))
        {
            var bound = 0d;
            for (var i = 0; i < a.ControlPoints.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                bound = Math.Max(bound, CollapseDistance(a.ControlPoints[i], b.ControlPoints[i]));
            }
            return bound;
        }
        if (a.Weights.IsEmpty && b.Weights.IsEmpty && a.Degree <= 17 && b.Degree <= 17)
            return a.GetCertifiedDeviationBound(b);
        return double.PositiveInfinity;
    }
}
