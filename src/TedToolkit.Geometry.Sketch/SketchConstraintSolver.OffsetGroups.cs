// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/sketch_modify.rs::{offset, offset_group, offset_side} on a frozen curve pool.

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
        cancellationToken.ThrowIfCancellationRequested();
        if (picks.IsEmpty)
            throw new ArgumentException("Choose one or more sources.", nameof(picks));
        if (symmetric && secondDistance.HasValue)
            throw new ArgumentException("Choose symmetry or an independent second side.", nameof(secondDistance));
        if (!(Math.Abs(distance) > ResidualTolerance && Math.Abs(distance) < MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (secondDistance is { } other && !(other > ResidualTolerance && other < MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(secondDistance));

        var accepted = Solve(source, cancellationToken);
        if (!accepted.Succeeded)
            return false;
        var original = OffsetPose(source, accepted.Points.AsSpan(), accepted.Segments.AsSpan(), accepted.Circles.AsSpan(),
            accepted.Arcs.AsSpan(), accepted.FitSplines.AsSpan());
        var pending = ImmutableArray.Create(picks);
        var groups = ImmutableArray.CreateBuilder<SketchOffsetGroup2d>();
        var pose = accepted;
        while (!pending.IsEmpty)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var walk = SelectOffsetWalk(original, pending.AsSpan(), eligible, followChain, construction, cancellationToken);
            if (walk.Remaining.Length >= pending.Length)
                return false;

            // Only the address layout accumulates. The candidate index always
            // comes from the solved original, including when two groups touch
            // after the first copy is made.
            var staged = OffsetPose(source, pose.Points.AsSpan(), pose.Segments.AsSpan(), pose.Circles.AsSpan(),
                pose.Arcs.AsSpan(), pose.FitSplines.AsSpan());
            if (walk.Sources.Length == 1)
            {
                if (TryOffsetSingle(staged, walk, distance, symmetric, secondDistance, cancellationToken) is not { } single)
                    return false;
                groups.Add(new(walk, single.Sides));
                pose = single.Geometry;
            }
            else
            {
                if (!walk.TryReplay(staged, distance, out var replay, symmetric, secondDistance, cancellationToken))
                    return false;
                groups.Add(new(walk, replay.Sides));
                pose = replay.Geometry;
            }
            pending = walk.Remaining;
        }
        result = new(groups.ToImmutable(), pose);
        return true;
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
