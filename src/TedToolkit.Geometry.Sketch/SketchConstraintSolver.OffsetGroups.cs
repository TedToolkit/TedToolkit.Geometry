// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/sketch_modify.rs::{offset, offset_group, offset_side, offset_rung, offset_ladder, offset_beyond} on a frozen curve pool.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Sketch;

/// <summary>One connected group and every side made from the same source walk.</summary>
/// <param name="Selection">The selected walk and the picks dispatched to the following groups.</param>
/// <param name="Sides">The ordered results for this walk, with addresses in the shared output pose.</param>
public sealed record SketchOffsetGroup2d(SketchOffsetWalk2d Selection, ImmutableArray<SketchOffsetSide2d> Sides);

/// <summary>The accepted geometry of one offset command across independent source groups.</summary>
/// <param name="Groups">The connected groups in first-pick order.</param>
/// <param name="Geometry">The common geometry. Each output address includes earlier groups and sides.</param>
public sealed record SketchOffsetGroups2d(ImmutableArray<SketchOffsetGroup2d> Groups, SketchSolveResult2d Geometry);

/// <summary>One directed output of one offset instance and the metadata applied to it.</summary>
/// <param name="Group">One-based pick group.</param>
/// <param name="Instance">One-based step from the original source.</param>
/// <param name="Driver">Driving distance slot. Symmetric sides share slot one.</param>
/// <param name="Selection">The actual walk used for this step.</param>
/// <param name="Side">The resulting curves and signed distance on the new walk.</param>
/// <param name="Infinite">Output lines that remain infinite.</param>
/// <param name="Construction">Output curves marked as construction geometry.</param>
public sealed record SketchOffsetRung2d(int Group, int Instance, int Driver, SketchOffsetWalk2d Selection,
    SketchOffsetSide2d Side, ImmutableArray<SketchCurveRef2d> Infinite, ImmutableArray<SketchCurveRef2d> Construction);

/// <summary>The complete geometry of one or more consecutive offsets.</summary>
/// <param name="Rungs">Outputs in group, instance and side order.</param>
/// <param name="Geometry">The shared final pose of every accepted side.</param>
public sealed record SketchOffsetLadder2d(ImmutableArray<SketchOffsetRung2d> Rungs, SketchSolveResult2d Geometry);

public static partial class SketchConstraintSolver
{
    /// <summary>Offsets every selected group in one transaction, sharing the original selection pool.</summary>
    /// <param name="source">Sketch geometry and authored constraints before the command.</param>
    /// <param name="picks">Distinct source curves in pick order.</param>
    /// <param name="eligible">The original curve pool, including every pick.</param>
    /// <param name="distance">Signed distance to the left of each walk. Positive distances shrink whole circles.</param>
    /// <param name="result">The complete new pose and all groups, or null on refusal.</param>
    /// <param name="followChain">Include unpicked connected curves of the same construction category.</param>
    /// <param name="construction">Curve addresses marked as construction geometry.</param>
    /// <param name="symmetric">Create the positive side first, then the equally distant negative side.</param>
    /// <param name="secondDistance">Independent positive distance on the opposite side.</param>
    /// <param name="cancellationToken">Cancels selection, fitting or solving.</param>
    /// <returns>True only if every requested group and side succeeds.</returns>
    /// <remarks>One instance per side. A closed group consumes the picks left on its corners and any selected
    /// line overrun on that side. Newly created curves never participate in the walk of a later group.</remarks>
    /// <exception cref="ArgumentException">The picks, pool, source bindings or side options are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A source address or distance is out of range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryReplayOffsetGroups(SketchSolveRequest2d source, ReadOnlySpan<SketchCurveRef2d> picks,
        ReadOnlySpan<SketchCurveRef2d> eligible, double distance, [NotNullWhen(true)] out SketchOffsetGroups2d? result,
        bool followChain = true, ReadOnlySpan<SketchCurveRef2d> construction = default, bool symmetric = false,
        double? secondDistance = null, CancellationToken cancellationToken = default)
    {
        result = null;
        if (!TryReplayOffsetLadder(source, picks, eligible, distance, 1, out var command, out _, followChain, construction,
                symmetric, secondDistance, cancellationToken: cancellationToken))
            return false;
        var groups = command.Rungs.GroupBy(rung => rung.Group)
            .Select(group => new SketchOffsetGroup2d(group.First().Selection, [.. group.Select(rung => rung.Side)]));
        result = new([.. groups], command.Geometry);
        return true;
    }

    /// <summary>Replays a ladder on each connected group, starting each new step from the preceding outputs.</summary>
    /// <param name="source">Sketch geometry and authored constraints before the command.</param>
    /// <param name="picks">Distinct source curves in pick order.</param>
    /// <param name="eligible">The original curve pool, including every pick.</param>
    /// <param name="distance">Signed distance to the left of each walk. Positive distances shrink whole circles.</param>
    /// <param name="instances">The number of successive offsets per side, from 1 to 100.</param>
    /// <param name="failedInstance">One-based refused step, or zero on success or source solve failure.</param>
    /// <param name="infinite">Original segments authored as infinite construction lines.</param>
    /// <param name="asConstruction">Mark every created output as construction geometry.</param>
    /// <param name="result">The complete new pose and all groups, or null on refusal.</param>
    /// <param name="followChain">Include unpicked connected curves of the same construction category.</param>
    /// <param name="construction">Curve addresses marked as construction geometry.</param>
    /// <param name="symmetric">Create the positive side first, then the equally distant negative side.</param>
    /// <param name="secondDistance">Independent positive distance on the opposite side.</param>
    /// <param name="cancellationToken">Cancels selection, fitting or solving.</param>
    /// <returns>True only if every requested group and side succeeds.</returns>
    /// <remarks>Instances are numbered from one. A closed group consumes the picks left on its corners and any selected
    /// line overrun on that side. Newly created curves never participate in the walk of a later group.</remarks>
    /// <exception cref="ArgumentException">The picks, pool, source bindings or side options are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A source address or distance is out of range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryReplayOffsetLadder(SketchSolveRequest2d source, ReadOnlySpan<SketchCurveRef2d> picks,
        ReadOnlySpan<SketchCurveRef2d> eligible, double distance, int instances,
        [NotNullWhen(true)] out SketchOffsetLadder2d? result, out int failedInstance,
        bool followChain = true, ReadOnlySpan<SketchCurveRef2d> construction = default, bool symmetric = false,
        double? secondDistance = null, ReadOnlySpan<SketchCurveRef2d> infinite = default, bool asConstruction = false,
        CancellationToken cancellationToken = default)
    {
        result = null;
        failedInstance = 0;
        cancellationToken.ThrowIfCancellationRequested();
        if (instances is < 1 or > 100)
            throw new ArgumentOutOfRangeException(nameof(instances));
        if (picks.IsEmpty)
            throw new ArgumentException("Choose one or more sources.", nameof(picks));
        if (symmetric && secondDistance.HasValue)
            throw new ArgumentException("Choose symmetry or an independent second side.", nameof(secondDistance));
        if (!(Math.Abs(distance) > ResidualTolerance && Math.Abs(distance) < MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (secondDistance is { } other && !(other > ResidualTolerance && other < MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(secondDistance));

        var unbounded = new HashSet<SketchCurveRef2d>();
        foreach (var curve in infinite)
        {
            if (curve.Kind != SketchCurveKind2d.Segment || !ContainsCurve(source, curve))
                throw new ArgumentOutOfRangeException(nameof(infinite));
            unbounded.Add(curve);
        }
        SketchCurveRef2d[] auxiliary = [.. construction, .. infinite];
        var accepted = Solve(source, cancellationToken);
        if (!accepted.Succeeded)
            return false;
        var original = OffsetPose(source, accepted.Points.AsSpan(), accepted.Segments.AsSpan(), accepted.Circles.AsSpan(),
            accepted.Arcs.AsSpan(), accepted.FitSplines.AsSpan());
        var pending = ImmutableArray.Create(picks);
        var rungs = ImmutableArray.CreateBuilder<SketchOffsetRung2d>();
        var group = 0;
        var pose = accepted;
        while (!pending.IsEmpty)
        {
            cancellationToken.ThrowIfCancellationRequested();
            failedInstance = 1;
            group++;
            var walk = SelectOffsetWalk(original, pending.AsSpan(), eligible, followChain, auxiliary, cancellationToken);
            if (walk.Remaining.Length >= pending.Length)
                return false;

            // Only the address layout accumulates. The candidate index always
            // comes from the solved original, including when two groups touch
            // after the first copy is made.
            var staged = OffsetPose(source, pose.Points.AsSpan(), pose.Segments.AsSpan(), pose.Circles.AsSpan(),
                pose.Arcs.AsSpan(), pose.FitSplines.AsSpan());
            if (ReplayOffsetGroup(staged, walk, distance, symmetric, secondDistance, cancellationToken) is not { } first)
                return false;
            pose = first.Geometry;
            var both = first.Sides.Length;
            // The first output owns the driving source list for both sides.
            // A short line dropped on this run no longer drives the drawing
            // flags, even if the opposite run has room for its copy.
            var inherited = AllGuides(walk, first.Sides[0]);
            for (var i = 0; i < both; i++)
                Append(walk, first.Sides[i], 1, secondDistance.HasValue ? i + 1 : 1, inherited);

            for (var step = 2; step <= instances; step++)
            {
                failedInstance = step;
                for (var i = 0; i < both; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var prior = rungs[rungs.Count - both];
                    var ids = prior.Side.Outputs.AsSpan();
                    if (ids.IsEmpty)
                        return false;
                    var current = OffsetPose(source, pose.Points.AsSpan(), pose.Segments.AsSpan(), pose.Circles.AsSpan(),
                        pose.Arcs.AsSpan(), pose.FitSplines.AsSpan());
                    // Each side walks only its own last copy. Stored arc ends can
                    // reverse the traversal, and corner rounds follow the copies.
                    var next = SelectOffsetWalk(current, ids, ids, followChain: false, cancellationToken: cancellationToken);
                    if (!next.Remaining.IsEmpty || !next.Strays.IsEmpty ||
                        FollowOffsetRung(current, prior, cancellationToken) is not { } run ||
                        ReplayOffsetGroup(current, next, run, false, null, cancellationToken) is not { } replay)
                        return false;
                    pose = replay.Geometry;
                    Append(next, replay.Sides[0], step, prior.Driver, AllGuides(next, replay.Sides[0]));
                }
            }
            pending = walk.Remaining;
        }
        result = new(rungs.ToImmutable(), pose);
        failedInstance = 0;
        return true;

        bool AllGuides(SketchOffsetWalk2d selection, SketchOffsetSide2d side) => side.Chain is { } chain
            ? chain.Pieces.All(piece => unbounded.Contains(piece.Source))
            : selection.Sources.All(item => unbounded.Contains(item.Curve));

        void Append(SketchOffsetWalk2d selection, SketchOffsetSide2d side, int number, int driver, bool inherited)
        {
            ImmutableArray<SketchCurveRef2d> lines = inherited ?
                [.. side.Outputs.Where(curve => curve.Kind == SketchCurveKind2d.Segment)] : [];
            unbounded.UnionWith(lines);
            rungs.Add(new(group, number, driver, selection, side, lines, asConstruction ? side.Outputs : lines));
        }
    }

    private static SketchOffsetChainReplay2d? ReplayOffsetGroup(SketchSolveRequest2d request, SketchOffsetWalk2d walk,
        double distance, bool symmetric, double? secondDistance, CancellationToken cancellationToken)
    {
        if (walk.Sources.Length == 1)
            return TryOffsetSingle(request, walk, distance, symmetric, secondDistance, cancellationToken);
        return walk.TryReplay(request, distance, out var replay, symmetric, secondDistance, cancellationToken) ? replay : null;
    }

    // offset_beyond reads a step past the normal dimension on the first
    // surviving source. A ring uses its signed distance even past the centre.
    private static double? FollowOffsetRung(SketchSolveRequest2d request, SketchOffsetRung2d prior, CancellationToken token)
    {
        var d = prior.Side.Distance;
        var first = prior.Side.Outputs[0];
        if (first.Kind == SketchCurveKind2d.Circle || Math.Abs(d) <= 1e-7)
            return d;
        var source = prior.Side.Chain is { } chain ? new SketchOffsetSource2d(chain.Pieces[0].Source, chain.Pieces[0].Forward) :
            prior.Selection.Sources[0];
        // The dimension uses the first stored span even on a backward walk.
        // The direction changes the normal, not the choice of span.
        var stored = source with { Forward = true };
        // Analytic links follow counterclockwise storage. The certified
        // source helper applies the authored display direction as well.
        if ((prior.Side.Chain is not null || prior.Selection.Sources.Length == 1) &&
            source.Curve.Kind == SketchCurveKind2d.Arc && request.Arcs[source.Curve.Index].IsReversed)
            stored = stored with { Forward = false };
        var curve = BuildFreeformOffsetSource(request, stored, token);
        if (curve is null)
            return null;
        var span = curve.GetBezierSpans()[0];
        var width = span.DomainEnd - span.DomainStart;
        var mid = span.Evaluate(span.DomainStart + .5 * width);
        var a = span.Evaluate(span.DomainStart + .4999 * width);
        var b = span.Evaluate(span.DomainStart + .5001 * width);
        if (!new Vector2d(b.X - a.X, b.Y - a.Y).TryUnitize(out var tangent))
            return d;
        var step = SketchAngles2d.Perpendicular(tangent) * (source.Forward ? d : -d);
        var foot = new Point2d(mid.X, mid.Y);
        var tip = new Line2d(foot, step).Evaluate(1);
        if (first.Kind == SketchCurveKind2d.Arc)
        {
            var arc = request.Arcs[first.Index];
            var center = request.Points[arc.Center].Position;
            var radius = tip.DistanceTo(center);
            if (step.Dot(center.OffsetFrom(tip)) > 0 && step.Length >= radius * .5 &&
                step.TryUnitize(out var toward))
                step = toward * (radius * .5);
            var beyond = new Line2d(tip, step).Evaluate(1);
            return Math.CopySign(d, beyond.DistanceTo(center) <= center.DistanceTo(request.Points[arc.Start].Position) ? 1 : -1);
        }

        if (first.Kind == SketchCurveKind2d.FitSpline)
        {
            var beyond = new Line2d(tip, step).Evaluate(1);
            return OffsetSampleSide(request, first.Index, beyond, Math.Abs(d), token);
        }
        if (first.Kind != SketchCurveKind2d.Segment)
            return null;
        var line = request.Segments[first.Index];
        var start = request.Points[line.Start].Position;
        var direction = request.Points[line.End].Position.OffsetFrom(start);
        var probe = new Line2d(tip, step).Evaluate(1);
        return Math.CopySign(d, direction.Cross(probe.OffsetFrom(start)) >= 0 ? 1 : -1);
    }

    // sketch_modify.rs::{offset_piece, piece_dist}: the seed of the
    // next walk follows its stored direction. Only the probe uses the
    // display polyline. The accepted copy still goes through certification.
    private static double OffsetSampleSide(SketchSolveRequest2d request, int index, Point2d beyond,
        double distance, CancellationToken token)
    {
        const int samples = 24;
        var spline = SketchFitSplineGeometry.Build(request.FitSplines[index], request.Points);
        var nodes = new Point2d[spline.Spans.Length * samples + 1];
        var count = 0;
        for (var indexSpan = 0; indexSpan < spline.Spans.Length; indexSpan++)
        {
            token.ThrowIfCancellationRequested();
            for (var i = 0; i < samples; i++)
            {
                var point = spline.AtSpan(indexSpan, i / (double)samples);
                nodes[count++] = new(point.X, point.Y);
            }
        }
        nodes[count++] = request.Points[request.FitSplines[index].Points[^1]].Position;
        Point2d? lastPositive = null;
        Point2d? lastNegative = null;
        var positive = double.PositiveInfinity;
        var negative = double.PositiveInfinity;
        for (var i = 0; i < count; i++)
        {
            if ((i & 255) == 0)
                token.ThrowIfCancellationRequested();
            var from = nodes[Math.Max(0, i - 1)];
            var to = nodes[Math.Min(i + 1, count - 1)];
            if (!to.OffsetFrom(from).TryUnitize(out var tangent))
                continue;
            var normal = new Line2d(nodes[i], SketchAngles2d.Perpendicular(tangent));
            Measure(normal.Evaluate(distance), ref lastPositive, ref positive);
            Measure(normal.Evaluate(-distance), ref lastNegative, ref negative);
        }
        return positive <= negative ? distance : -distance;

        void Measure(Point2d end, ref Point2d? previous, ref double best)
        {
            if (previous is { } start)
            {
                var v = end.OffsetFrom(start);
                var t = v.LengthSquared > 0 ? Math.Clamp(beyond.OffsetFrom(start).Dot(v) / v.LengthSquared, 0, 1) : 0;
                var near = new Point2d(start.X + t * v.X, start.Y + t * v.Y);
                best = Math.Min(best, beyond.DistanceTo(near));
            }
            previous = end;
        }
    }

    private static SketchOffsetChainReplay2d? TryOffsetSingle(SketchSolveRequest2d request, SketchOffsetWalk2d walk,
        double distance, bool symmetric, double? secondDistance, CancellationToken cancellationToken)
    {
        var source = walk.Sources[0];
        var curve = source.Curve;
        double[] runs = symmetric ? [Math.Abs(distance), -Math.Abs(distance)] :
            secondDistance is { } second ? [distance, -second * Math.Sign(distance)] : [distance];
        var sides = ImmutableArray.CreateBuilder<SketchOffsetSide2d>(runs.Length);
        if (curve.Kind is not (SketchCurveKind2d.Segment or SketchCurveKind2d.Arc or SketchCurveKind2d.Circle))
        {
            var offset = new SketchFreeformOffset2d(source);
            var current = request;
            SketchSolveResult2d? fitted = null;
            foreach (var d in runs)
            {
                if (!offset.TryBuild(current, d, out var geometry, cancellationToken))
                {
                    // A simple linked fit may fail at a fold. Rebuild from the
                    // original source so trimming never inherits a partial side.
                    return TryReplayOffsetChain(request, walk.Sources.AsSpan(), distance, walk.Closed, out var trimmed,
                        symmetric, secondDistance, cancellationToken) ? trimmed : null;
                }
                fitted = geometry.SolveAttachments(request, cancellationToken);
                if (!fitted.Succeeded)
                    return null;
                sides.Add(new(d, [geometry.Output], null, false));
                current = OffsetPose(request, fitted.Points.AsSpan(), fitted.Segments.AsSpan(), fitted.Circles.AsSpan(),
                    fitted.Arcs.AsSpan(), fitted.FitSplines.AsSpan());
            }
            return new(walk.Sources, sides.MoveToImmutable(), fitted!);
        }

        var points = request.Points.ToArray().ToList();
        var segments = request.Segments.ToArray().ToList();
        var circles = request.Circles.ToArray().ToList();
        var arcs = request.Arcs.ToArray().ToList();
        var copies = new List<SketchOffset2d>(runs.Length);
        foreach (var d in runs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            SketchCurveRef2d output;
            if (curve.Kind == SketchCurveKind2d.Circle)
            {
                var circle = request.Circles[curve.Index];
                output = new(curve.Kind, circles.Count);
                circles.Add(new(circle.Center, circle.Radius));
            }
            else
            {
                var span = OffsetGeometry.Binding(request, curve);
                var start = points.Count;
                points.Add(new(points[span.Start].Position));
                points.Add(new(points[span.End].Position));
                if (curve.Kind == SketchCurveKind2d.Segment)
                {
                    output = new(curve.Kind, segments.Count);
                    segments.Add(new(start, start + 1));
                }
                else
                {
                    output = new(curve.Kind, arcs.Count);
                    arcs.Add(new(span.Center, start, start + 1));
                }
            }
            copies.Add(new(curve, output, d));
            sides.Add(new(d, [output], null, false));
        }
        var expanded = OffsetPose(request, points.ToArray(), segments.ToArray(), circles.ToArray(), arcs.ToArray(),
            request.FitSplines);
        var pose = SolveWithOffsets(expanded, [.. copies], cancellationToken: cancellationToken);
        return pose.Succeeded ? new(walk.Sources, sides.MoveToImmutable(), pose) : null;
    }
}
