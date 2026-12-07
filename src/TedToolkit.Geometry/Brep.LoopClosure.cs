// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/loopuse.rs::{is_closed_3d,junction_tolerance}.

namespace TedToolkit.Geometry;

/// <summary>Describes the outcome of a face loop's spatial closure check.</summary>
public enum BrepLoopClosureStatus
{
    /// <summary>All evaluated junctions are within their tolerances.</summary>
    Closed,
    /// <summary>At least one junction exceeds its tolerance.</summary>
    Open,
    /// <summary>The available junctions could not establish closure.</summary>
    Unmeasured,
}

/// <summary>The closure decision and the junction used to report it.</summary>
/// <param name="Status">The spatial closure decision.</param>
/// <param name="TrimIndex">The directed trim before the witness junction, when available.</param>
/// <param name="Gap">The measured endpoint separation in model units.</param>
/// <param name="Tolerance">The permitted endpoint separation at the junction.</param>
public readonly record struct BrepLoopClosureCheck(BrepLoopClosureStatus Status, int? TrimIndex = null,
    double Gap = 0, double Tolerance = 0);

public sealed partial class Brep
{
    /// <summary>Checks the spatial endpoint gaps between consecutive edges of an oriented face loop.</summary>
    /// <param name="faceUse">The face and side that select the traversal direction.</param>
    /// <param name="loop">The loop belonging to the face.</param>
    /// <param name="cancellationToken">Cancels the junction scan.</param>
    /// <returns>The decision and the largest tolerance excess, or the largest gap when closed.</returns>
    /// <remarks>Point loops are closed. Singular UV trims do not add spatial edges. Both edge tolerances
    /// contribute. A shared vertex can enlarge the allowance only if its zone meets both endpoints.</remarks>
    /// <exception cref="ArgumentException">The loop belongs to another face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepLoopClosureCheck CheckLoopClosure(BrepFaceUse faceUse, BrepLoopId loop,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var boundary = GetFaceLoop(faceUse, loop);
        if (boundary.Vertex.HasValue)
            return new(BrepLoopClosureStatus.Closed);

        var first = -1;
        var previous = -1;
        var pass = new BrepLoopClosureCheck(BrepLoopClosureStatus.Closed);
        BrepLoopClosureCheck? failure = null;
        int? unmeasured = null;
        for (var i = 0; i < boundary.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadDirectedLoopTrim(boundary, i, faceUse.IsReversed).Edge is null)
                continue;
            if (first < 0)
                first = i;
            else
                CheckJunction(previous, i);
            previous = i;
        }
        if (first < 0)
            return new(BrepLoopClosureStatus.Unmeasured);
        CheckJunction(previous, first);
        return failure ?? (unmeasured is { } index ? new(BrepLoopClosureStatus.Unmeasured, index) : pass);

        void CheckJunction(int endIndex, int startIndex)
        {
            var endTrim = ReadDirectedLoopTrim(boundary, endIndex, faceUse.IsReversed);
            var startTrim = ReadDirectedLoopTrim(boundary, startIndex, faceUse.IsReversed);
            var endEdge = GetEdge(endTrim.Edge!.Value);
            var startEdge = GetEdge(startTrim.Edge!.Value);
            try
            {
                var end = ReadLoopGapEndpoint(endTrim, atStart: false).Point;
                var start = ReadLoopGapEndpoint(startTrim, atStart: true).Point;
                var gap = start.OffsetFrom(end).Length;
                var tolerance = ReadLoopJunctionTolerance(endTrim, endEdge, end, startTrim, startEdge, start, gap);
                if (!double.IsFinite(gap))
                    unmeasured ??= endIndex;
                else if (gap > tolerance)
                {
                    if (failure is null || gap - tolerance > failure.Value.Gap - failure.Value.Tolerance)
                        failure = new(BrepLoopClosureStatus.Open, endIndex, gap, tolerance);
                }
                else if (gap > pass.Gap)
                    pass = new(BrepLoopClosureStatus.Closed, endIndex, gap, tolerance);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
            {
                unmeasured ??= endIndex;
            }
        }
    }

    private double ReadLoopJunctionTolerance(BrepTrim endTrim, BrepEdge endEdge, Point3d end,
        BrepTrim startTrim, BrepEdge startEdge, Point3d start, double gap)
    {
        var tolerance = endEdge.Tolerance + startEdge.Tolerance;
        var endVertex = endTrim.IsReversed ? endEdge.StartVertex : endEdge.EndVertex;
        var startVertex = startTrim.IsReversed ? startEdge.EndVertex : startEdge.StartVertex;
        if (gap > tolerance && endVertex is { } shared && shared == startVertex)
        {
            var vertex = GetVertex(shared);
            if (end.OffsetFrom(vertex.Point).Length <= endEdge.Tolerance + vertex.Tolerance &&
                start.OffsetFrom(vertex.Point).Length <= startEdge.Tolerance + vertex.Tolerance)
                tolerance += 2 * vertex.Tolerance;
        }
        return tolerance;
    }
}
