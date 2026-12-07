// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the gap reports in solidcore/src/heal/stitch/p2.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A topology edit that closed a gap during sewing.</summary>
public abstract record BrepStitchChange
{
    private BrepStitchChange() { }

    /// <summary>Two vertices merged at the kept vertex's position.</summary>
    /// <param name="Kept">The surviving vertex.</param>
    /// <param name="Removed">The merged vertex.</param>
    public sealed record VertexMerge(BrepVertexId Kept, BrepVertexId Removed) : BrepStitchChange;

    /// <summary>Two boundary edges shared one surviving curve and interval.</summary>
    /// <param name="Kept">The surviving edge.</param>
    /// <param name="Removed">The merged edge.</param>
    public sealed record EdgeMerge(BrepEdgeId Kept, BrepEdgeId Removed) : BrepStitchChange;

    /// <summary>A short edge and one of its endpoints were collapsed into the other endpoint.</summary>
    /// <param name="Edge">The collapsed edge.</param>
    /// <param name="Kept">The surviving vertex.</param>
    /// <param name="Removed">The collapsed vertex.</param>
    public sealed record ShortEdgeCollapse(BrepEdgeId Edge, BrepVertexId Kept, BrepVertexId Removed) : BrepStitchChange;

    /// <summary>A boundary edge was split at the projected parameter of an existing vertex.</summary>
    /// <param name="Edge">The original edge.</param>
    /// <param name="Vertex">The vertex reused as the split point.</param>
    /// <param name="Parameter">The split parameter on the original curve.</param>
    public sealed record EdgeSplit(BrepEdgeId Edge, BrepVertexId Vertex, double Parameter) : BrepStitchChange;
}

/// <summary>The geometric gap bound and stored tolerance change for one sewing edit.</summary>
/// <param name="Pass">The one-based sewing pass.</param>
/// <param name="Change">The edit with IDs in that pass's working topology.</param>
/// <param name="GapUpperBound">An upper bound on the pre-edit gap, in model units.</param>
/// <param name="ToleranceBefore">The kept edge or vertex's pre-edit tolerance.</param>
/// <param name="ToleranceAfter">The same entity's tolerance immediately after the edit.</param>
/// <param name="ToleranceGrowth">An outward-rounded upper bound on the positive tolerance increase.</param>
/// <remarks>An edit or pass can remove, create or remap entities. The edit IDs belong to its working topology.</remarks>
public readonly record struct BrepStitchClosure(int Pass, BrepStitchChange Change, double GapUpperBound,
    double ToleranceBefore, double ToleranceAfter, double ToleranceGrowth);

/// <summary>The sewn body and its certified closure reports in edit order.</summary>
/// <param name="Body">The sewn snapshot with oriented surface charts.</param>
/// <param name="Closures">Vertex joins, edge joins, short edge collapses and splits across the sewing passes.</param>
public sealed record BrepStitchClosureResult(Brep Body, ImmutableArray<BrepStitchClosure> Closures);

public static partial class BrepStitcher
{
    /// <summary>Sews and orients a body and certifies the gap at each closure.</summary>
    /// <param name="source">The input B-rep snapshot.</param>
    /// <param name="modelTolerance">The positive finite body tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels sewing or a gap proof.</param>
    /// <exception cref="ArgumentNullException">The input is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The body tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A closed gap has no finite certificate.</exception>
    /// <seealso cref="StitchAndOrient(Brep,double)"/>
    public static BrepStitchClosureResult StitchAndOrientWithReport(Brep source, double modelTolerance = 1e-5,
        CancellationToken cancellationToken = default) =>
        StitchAndOrientWithReport([source], modelTolerance, cancellationToken);

    /// <summary>Assembles, sews and orients snapshots and certifies the gap at each closure.</summary>
    /// <param name="sources">Input snapshots in stitch representative preference order.</param>
    /// <param name="modelTolerance">The positive finite body tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels sewing or a gap proof.</param>
    /// <exception cref="ArgumentNullException">An input is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The body tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A closed gap has no finite certificate.</exception>
    /// <remarks>A failed proof leaves the input snapshots unchanged.</remarks>
    public static BrepStitchClosureResult StitchAndOrientWithReport(ReadOnlySpan<Brep> sources,
        double modelTolerance = 1e-5, CancellationToken cancellationToken = default)
    {
        var closures = new List<BrepStitchClosure>();
        var body = StitchAndOrientCore(sources, modelTolerance, closures, cancellationToken);
        return new(body, [.. closures]);
    }

    private sealed record ClosureTracking(int Pass, List<BrepStitchClosure>? Reports, CancellationToken CancellationToken);

    private sealed partial class StitchState
    {
        private readonly ClosureTracking? _closureTracking;
        private readonly double[]? _vertexTolerances;

        private void TrackVertexClosure(BrepVertexId kept, BrepVertexId removed)
        {
            if (_vertexTolerances is not { } tolerances)
                return;

            var first = Position(kept);
            var second = Position(removed);
            var before = tolerances[kept.Index];
            var after = Math.Max(before, tolerances[removed.Index] + first.OffsetFrom(second).Length);
            if (_closureTracking!.Reports is not null)
            {
                _closureTracking.CancellationToken.ThrowIfCancellationRequested();
                if (!CurveGapQueries.TryBoundPointDistance(first, second, out var bound))
                    throw new NotSupportedException("The merged vertices have no finite gap certificate.");
                ReportClosure(new BrepStitchChange.VertexMerge(kept, removed), bound, before, after);
            }
            tolerances[kept.Index] = after;
        }

        private void TrackEdgeClosure(BrepEdgeId kept, BrepEdgeId removed, EdgeJoin join)
        {
            if (_vertexTolerances is not { } tolerances)
                return;

            var first = _edges[kept.Index];
            var second = _edges[removed.Index];
            var before = first.Tolerance;
            var distance = join.Gap;
            var radius = Math.Max(distance + Math.Max(before, second.Tolerance), 2 * distance);
            var after = radius > 1.1 * before ? radius : before;
            if (_closureTracking!.Reports is not null)
            {
                _closureTracking.CancellationToken.ThrowIfCancellationRequested();
                if (!first.Curve.TryBoundCorrespondenceGap(first.Interval, second.Curve, second.Interval, out var bound,
                        join.Reversed, _closureTracking.CancellationToken))
                    throw new NotSupportedException("The merged boundary curves have no finite gap certificate.");
                ReportClosure(new BrepStitchChange.EdgeMerge(kept, removed), bound, before, after);
            }
            if (after > before)
            {
                _edges[kept.Index] = first with { Tolerance = after };
                if (Endpoints(first) is { } ends)
                {
                    tolerances[ends.A.Index] = Math.Max(tolerances[ends.A.Index], after);
                    tolerances[ends.B.Index] = Math.Max(tolerances[ends.B.Index], after);
                }
            }
        }

        private void TrackShortEdgeClosure(BrepEdgeId id, BrepVertexId kept, BrepVertexId removed)
        {
            if (_closureTracking is not { Reports: not null } tracking)
                return;

            tracking.CancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[id.Index];
            var tolerance = _vertexTolerances![kept.Index];
            if (!edge.Curve.TryBoundDistanceToPoint(edge.Interval, Position(kept), out var bound))
                throw new NotSupportedException("The collapsed boundary curve has no finite gap certificate.");
            ReportClosure(new BrepStitchChange.ShortEdgeCollapse(id, kept, removed), bound, tolerance, tolerance);
        }

        private void TrackSplitClosure(BrepEdgeId id, BrepEdge edge, BrepVertexId vertex, double parameter)
        {
            if (_vertexTolerances is not { } tolerances)
                return;

            var point = Position(vertex);
            var distance = edge.Curve.Evaluate(parameter).OffsetFrom(point).Length;
            var before = tolerances[vertex.Index];
            // The native split gives the projected vertex the greater zone before the subsequent merge.
            var after = Math.Max(before, edge.Tolerance) + distance;
            if (_closureTracking!.Reports is not null)
            {
                _closureTracking.CancellationToken.ThrowIfCancellationRequested();
                if (!edge.Curve.TryBoundDistanceToPoint(new(parameter, parameter), point, out var bound))
                    throw new NotSupportedException("The boundary split has no finite gap certificate.");
                ReportClosure(new BrepStitchChange.EdgeSplit(id, vertex, parameter), bound, before, after);
            }
            tolerances[vertex.Index] = after;
        }

        private void ReportClosure(BrepStitchChange change, double bound, double before, double after)
        {
            var growth = after > before ? ((RoundedInterval)after).TightSubtract(before).High : 0;
            if (!double.IsFinite(after) || !double.IsFinite(growth))
                throw new NotSupportedException("The stitch closure has no finite tolerance growth certificate.");

            _closureTracking!.Reports!.Add(new(_closureTracking.Pass, change, bound, before, after, growth));
        }
    }
}
