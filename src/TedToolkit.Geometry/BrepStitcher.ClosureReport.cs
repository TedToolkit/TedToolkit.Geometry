// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the gap reports in solidcore/src/heal/stitch/p2.rs.
// Joined planar sides adapt solidcore-kernel/src/topology/edgeuse/p3.rs::cover_joined_faces.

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

    private sealed record ClosureTracking(int Pass, List<BrepStitchClosure>? Reports, CancellationToken CancellationToken,
        bool CoverJoinedFaces = false);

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
            // Straight pairs have zero curve-comparison error. The retained line can still
            // miss the bounded surface of the incoming face (#18166). This is a separate
            // cover and must not change pair ordering, the reported gap or its growth rule.
            if (_closureTracking!.CoverJoinedFaces && join.Affine && distance == 0)
                after = CoverJoinedPlanarSide(first, removed, join.Reversed, after);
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

        private double CoverJoinedPlanarSide(BrepEdge kept, BrepEdgeId removed, bool reversed, double tolerance)
        {
            var incoming = _edges[removed.Index];
            if (_edgeFaces[removed.Index] is not [var owner] ||
                kept.Curve is not LineSegment3d line || incoming.Curve is not LineSegment3d side ||
                !IsSegmentWindow(kept.Interval) || !IsSegmentWindow(incoming.Interval))
                return tolerance;

            if (kept.Interval == new ParameterInterval(0, 1) && incoming.Interval == kept.Interval &&
                line.Start == (reversed ? side.End : side.Start) && line.End == (reversed ? side.Start : side.End))
                return tolerance;

            // SplitBoundary retains the original segment. Its full control side proves that
            // every subinterval lies on the incoming patch. Compare only the paired pieces.
            var face = _source.Faces[owner];
            var patch = face.Surface;
            if (face.ProceduralSweep is not null || face.ProceduralBlend is not null ||
                face.OffsetDefinition is not null || face.DraftedSurface is not null ||
                SurfaceParameterCurves.TryReadAffinePatch(patch, relativeTolerance: 0) is null ||
                !IsPatchSide(patch.ControlPoints, side.Start, side.End))
                return tolerance;

            // The separation of two affine paths is convex. Enclose the interpolations
            // at both ends before taking the norm, including rounding at a split point.
            var first = Gap(kept.Interval.Min, reversed ? incoming.Interval.Max : incoming.Interval.Min);
            var last = Gap(kept.Interval.Max, reversed ? incoming.Interval.Min : incoming.Interval.Max);
            var bound = Math.Max(first, last);
            if (!double.IsFinite(bound) || bound <= tolerance)
                return tolerance;
            if (bound < 1000 * _source.Tolerance)
                return bound;

            // Past the body limit a sample can only admit a converged bound. Never
            // substitute the sample for the proof, even if a projection fails.
            const int samples = 32;
            var seen = 0d;
            try
            {
                for (var i = 0; i <= samples; i++)
                {
                    var point = line.Evaluate(kept.Interval.Evaluate((double)i / samples));
                    if (!point.IsFinite || !patch.TryDropPoint(point, out var drop) || !double.IsFinite(drop.Distance))
                        return tolerance;
                    seen = Math.Max(seen, drop.Distance);
                }
            }
            catch (ArithmeticException)
            {
                return tolerance;
            }
            return bound <= 2 * seen ? bound : tolerance;

            static bool IsSegmentWindow(ParameterInterval range) =>
                0 <= range.Min && range.Min < range.Max && range.Max <= 1;

            double Gap(double u, double v)
            {
                RoundedInterval Difference(double a, double b, double c, double d) =>
                    RoundedInterval.InterpolateConvex(a, b, u).TightSubtract(RoundedInterval.InterpolateConvex(c, d, v));

                var delta = new RoundedVector3d(
                    Difference(line.Start.X, line.End.X, side.Start.X, side.End.X),
                    Difference(line.Start.Y, line.End.Y, side.Start.Y, side.End.Y),
                    Difference(line.Start.Z, line.End.Z, side.Start.Z, side.End.Z));
                return delta.ScaledLength().High;
            }

            static bool IsPatchSide(ReadOnlySpan<Point3d> corners, Point3d a, Point3d b) =>
                corners[0] == a && (corners[1] == b || corners[2] == b) ||
                corners[3] == a && (corners[1] == b || corners[2] == b) ||
                corners[0] == b && (corners[1] == a || corners[2] == a) ||
                corners[3] == b && (corners[1] == a || corners[2] == a);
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
