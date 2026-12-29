// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts command/sketch_modify.rs::{offset_runs, offset_group, offset_side} for an ordered walk.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Sketch;

/// <summary>One side of a walked offset in the shared result address space.</summary>
/// <param name="Distance">Signed distance to the left of the source traversal.</param>
/// <param name="Outputs">Curve addresses in creation order, copies before any analytic rounds.</param>
/// <param name="Chain">The retained source bindings of an analytic chain, including explicit corner rounds.</param>
/// <param name="IsTrimmed">Whether the free-form branch cut away crossing runs.</param>
public sealed record SketchOffsetSide2d(double Distance, ImmutableArray<SketchCurveRef2d> Outputs,
    SketchOffsetChain2d? Chain, bool IsTrimmed);

/// <summary>An accepted offset of one ordered source group.</summary>
/// <param name="Walk">The complete directed selection, including any line omitted on one side.</param>
/// <param name="Sides">The results in distance order, both or neither for a two-sided command.</param>
/// <param name="Geometry">The common solved geometry containing the original curves and both sets of derived addresses.</param>
public sealed record SketchOffsetChainReplay2d(ImmutableArray<SketchOffsetSource2d> Walk,
    ImmutableArray<SketchOffsetSide2d> Sides, SketchSolveResult2d Geometry);

public static partial class SketchConstraintSolver
{
    /// <summary>Builds one or both sides of an already ordered walk over an accepted sketch pose.</summary>
    /// <param name="source">The solved source geometry and authored constraints.</param>
    /// <param name="walk">Distinct curves in connected traversal order, with their directions.</param>
    /// <param name="distance">Signed primary distance toward the left of the walk.</param>
    /// <param name="closed">Whether the end of the walk meets its start.</param>
    /// <param name="result">The complete accepted geometry, or null if either side is refused.</param>
    /// <param name="symmetric">Create the positive side first, then the equally distant negative side.</param>
    /// <param name="secondDistance">Independent positive distance on the opposite side.</param>
    /// <param name="cancellationToken">Cancels assembly or solving.</param>
    /// <returns>True when all requested sides have a valid offset and attachment solve.</returns>
    /// <remarks>The walk is selected before offsetting. A line whose copy is overrun can be absent from
    /// one side while remaining selected on the other. Mixed spline walks use the certified trim path
    /// on the entire walk. Pass the original signed direction again for an edit.</remarks>
    /// <exception cref="ArgumentException">The selection repeats a curve or requests conflicting second sides.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The source address, walk length or signed distance is out of range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryReplayOffsetChain(SketchSolveRequest2d source, ReadOnlySpan<SketchOffsetSource2d> walk, double distance,
        bool closed, [NotNullWhen(true)] out SketchOffsetChainReplay2d? result, bool symmetric = false,
        double? secondDistance = null, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (symmetric && secondDistance.HasValue)
            throw new ArgumentException("Choose symmetry or an independent second side.", nameof(secondDistance));
        if (!(Math.Abs(distance) > ResidualTolerance && Math.Abs(distance) < MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (secondDistance is { } other && !(other > ResidualTolerance && other < MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(secondDistance));
        if (walk.IsEmpty || walk.Length > 500)
            throw new ArgumentOutOfRangeException(nameof(walk));

        var seen = new HashSet<SketchCurveRef2d>();
        var mixed = false;
        foreach (var span in walk)
        {
            if (!ContainsCurve(source, span.Curve))
                throw new ArgumentOutOfRangeException(nameof(walk));
            if (!seen.Add(span.Curve))
                throw new ArgumentException("Each walked curve must appear once.", nameof(walk));
            mixed |= span.Curve.Kind is not (SketchCurveKind2d.Segment or SketchCurveKind2d.Arc);
        }
        if (mixed && walk.Length > 256)
            return false;
        var order = ImmutableArray.Create(walk);
        double[] runs = symmetric ? [Math.Abs(distance), -Math.Abs(distance)] :
            secondDistance is { } second ? [distance, -second * Math.Sign(distance)] : [distance];
        var sides = ImmutableArray.CreateBuilder<SketchOffsetSide2d>(runs.Length);
        var chains = new List<SketchOffsetChain2d>();
        var pose = Solve(source, cancellationToken);
        if (!pose.Succeeded)
            return false;
        foreach (var d in runs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var request = OffsetPose(source, pose.Points.AsSpan(), pose.Segments.AsSpan(), pose.Circles.AsSpan(),
                pose.Arcs.AsSpan(), pose.FitSplines.AsSpan());
            // The command dispatches a mixed walk before its line-copy pass.
            // Trimming must see every span, even a short line between two curves.
            if (mixed)
            {
                var plan = SketchOffsetChainPlan.Build(request, walk, d, cancellationToken, preserveForms: true);
                if (plan is null || plan.Closed != closed ||
                    SketchFreeformOffsetChainGeometry2d.Build(new(walk), request, plan, d, null, out _, cancellationToken) is not { } fitted)
                    return false;
                pose = fitted.SolveAttachments(source, cancellationToken);
                sides.Add(new(d, [.. fitted.Outputs.Select(output => output.Curve)], null, fitted.IsTrimmed));
            }
            else
            {
                if (!OffsetGeometry.TryAssembleChain(request, walk, d, closed, out var chain, out var outputs,
                        out var points, out var segments, out var arcs, cancellationToken))
                    return false;
                chains.Add(chain);
                var expanded = OffsetPose(source, points, segments, pose.Circles.AsSpan(), arcs, pose.FitSplines.AsSpan());
                pose = SolveWithOffsetChains(expanded, [.. chains], cancellationToken: cancellationToken);
                sides.Add(new(d, outputs, chain, false));
            }
            if (!pose.Succeeded)
                return false;
        }
        result = new(order, sides.MoveToImmutable(), pose);
        return true;
    }

    private static SketchSolveRequest2d OffsetPose(SketchSolveRequest2d source, ReadOnlySpan<SketchPoint2d> points,
        ReadOnlySpan<SketchSegment2d> segments, ReadOnlySpan<SketchCircle2d> circles, ReadOnlySpan<SketchArc2d> arcs,
        ReadOnlySpan<SketchFitSpline2d> fits) => new(points)
    {
        Segments = segments, Circles = circles, Arcs = arcs, FitSplines = fits,
        Conics = source.Conics, Ellipses = source.Ellipses, EllipseRadii = source.EllipseRadii,
        ControlSplines = source.ControlSplines, PointConstraints = source.PointConstraints,
        SegmentConstraints = source.SegmentConstraints, SegmentRelations = source.SegmentRelations,
        CircleConstraints = source.CircleConstraints, ArcConstraints = source.ArcConstraints,
        PointCurveConstraints = source.PointCurveConstraints, CurvePairConstraints = source.CurvePairConstraints,
        PatternPoints = source.PatternPoints, ConstraintOrder = source.ConstraintOrder,
    };

    private sealed partial class OffsetGeometry
    {
        public static bool TryAssembleChain(SketchSolveRequest2d sketch, ReadOnlySpan<SketchOffsetSource2d> walk,
            double distance, bool closed, out SketchOffsetChain2d chain, out ImmutableArray<SketchCurveRef2d> outputs,
            out SketchPoint2d[] points, out SketchSegment2d[] segments, out SketchArc2d[] arcs, CancellationToken cancellationToken)
        {
            chain = null!;
            outputs = [];
            points = [];
            segments = [];
            arcs = [];
            if (!TryReduce(sketch, walk, distance, closed, out var kept, cancellationToken))
                return false;
            var count = kept.Length;
            // The walk has already been selected. Dropping an overrun span
            // may introduce a deliberate gap only between its two neighbors.
            var firstBinding = Binding(sketch, walk[0].Curve);
            var previous = walk[0].Forward ? firstBinding.End : firstBinding.Start;
            for (var i = 1; i < walk.Length + (closed ? 1 : 0); i++)
            {
                var item = walk[i % walk.Length];
                var joint = Binding(sketch, item.Curve);
                var from = item.Forward ? joint.Start : joint.End;
                if (sketch.Points[previous].Position.DistanceTo(sketch.Points[from].Position) > 1e-6)
                    return false;
                previous = item.Forward ? joint.End : joint.Start;
            }
            var basePoints = sketch.Points.ToArray();
            var shifted = new OffsetSpan[count];
            var bindings = new OffsetBinding[count];
            for (var i = 0; i < count; i++)
            {
                var item = kept[i];
                var binding = Binding(sketch, item.Curve);
                bindings[i] = item.Forward ? binding : binding with { Start = binding.End, End = binding.Start };
                if (!TryBuildSpan(basePoints, new(item.Curve, default, distance, item.Forward), binding, out _, out shifted[i]))
                    return false;
            }

            // Allocate a second point only for a round. A dropped shoulder's
            // neighbors reuse their single intersection and own no phantom ID.
            var joints = new (int End, int Start)[closed ? count : count + 1];
            var positions = basePoints.ToList();
            var lines = sketch.Segments.ToArray().ToList();
            var curves = sketch.Arcs.ToArray().ToList();
            var rounds = new List<SketchOffsetChainRound2d>();
            for (var i = 0; i < joints.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!closed && (i == 0 || i == count))
                {
                    var tip = Add(i == 0 ? shifted[0].Start : shifted[^1].End);
                    joints[i] = (tip, tip);
                    continue;
                }
                var before = (i + count - 1) % count;
                var a = shifted[before];
                var b = shifted[i];
                var point = a.End;
                if (point.DistanceTo(b.Start) < 1e-6 || Nearest(a, b, out point))
                {
                    var joint = Add(point);
                    joints[i] = (joint, joint);
                }
                else
                {
                    var center = bindings[before].End;
                    if (basePoints[center].Position.DistanceTo(basePoints[bindings[i].Start].Position) >= 1e-7)
                        return false;
                    joints[i] = (Add(a.End), Add(b.Start));
                    rounds.Add(new(before, 0));
                }
            }

            var pieces = ImmutableArray.CreateBuilder<SketchOffsetChainPiece2d>(count);
            var addresses = ImmutableArray.CreateBuilder<SketchCurveRef2d>();
            for (var i = 0; i < count; i++)
            {
                var item = kept[i];
                var start = joints[i].Start;
                var end = joints[(i + 1) % joints.Length].End;
                var id = item.Curve.Kind == SketchCurveKind2d.Segment
                    ? new SketchCurveRef2d(SketchCurveKind2d.Segment, lines.Count)
                    : new SketchCurveRef2d(SketchCurveKind2d.Arc, curves.Count);
                if (item.Curve.Kind == SketchCurveKind2d.Segment)
                    lines.Add(new(start, end));
                else
                    curves.Add(item.Forward ? new(bindings[i].Center, start, end) :
                        new(bindings[i].Center, end, start, IsReversed: true));
                pieces.Add(new(item.Curve, id, item.Forward));
                addresses.Add(id);
            }
            for (var i = 0; i < rounds.Count; i++)
            {
                var after = rounds[i].AfterPiece;
                var (end, start) = joints[(after + 1) % count];
                var center = bindings[after].End;
                rounds[i] = new(after, curves.Count);
                addresses.Add(new(SketchCurveKind2d.Arc, curves.Count));
                curves.Add(distance < 0 ? new(center, end, start) : new(center, start, end, IsReversed: true));
            }
            points = positions.ToArray();
            segments = lines.ToArray();
            arcs = curves.ToArray();
            chain = new(pieces.MoveToImmutable(), distance, closed) { Rounds = [.. rounds] };
            outputs = addresses.ToImmutable();
            return true;

            int Add(Point2d point)
            {
                positions.Add(new(point));
                return positions.Count - 1;
            }
        }
    }
}
