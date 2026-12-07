// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts find_rollover_side_edge and the interval advance in fillet_solver/p5/recovery.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a classified rail and the chart of that rail on the original blend.</summary>
/// <param name="Rail">The original rail on its support face.</param>
/// <param name="Analysis">The classification to traverse.</param>
/// <param name="BlendParameters">A UV spline on the blend with the original rail parameterization.</param>
/// <param name="StartProcessed">Whether the start vertex already has its resolved position.</param>
/// <param name="EndProcessed">Whether the end vertex already has its resolved position.</param>
public sealed record BlendRolloverSideSearch(BlendRolloverRail Rail, BlendRolloverRailAnalysis Analysis,
    BSplineCurve BlendParameters, bool StartProcessed = true, bool EndProcessed = true);

/// <summary>Represents a continuation around a corner of the original support.</summary>
/// <param name="Use">The next oriented boundary occurrence in its natural face loop.</param>
/// <param name="ReverseLoop">Whether the walk reverses that occurrence and its loop.</param>
/// <param name="Vertex">The original corner vertex reached by this walk.</param>
public readonly record struct BlendRolloverCornerWalk(BrepEdgeUseReference Use, bool ReverseLoop, BrepVertexId Vertex);

/// <summary>Represents the side edge decision for a rail interval.</summary>
/// <param name="IntervalIndex">The selected interval after skipping ineligible ones.</param>
/// <param name="Edge">The selected original side edge, when there is a crossing to recover.</param>
/// <param name="IsTangent">Whether the two side supports are tangent at the tested station.</param>
/// <param name="OppositeNormals">Whether the natural support normals oppose one another.</param>
/// <param name="TrimSideFaces">Whether the walk encountered a side that needs trimming.</param>
/// <param name="Corner">The next occurrence when this interval walks around a corner.</param>
public readonly record struct BlendRolloverSideChoice(int IntervalIndex, BrepEdgeId? Edge, bool IsTangent,
    bool OppositeNormals, bool TrimSideFaces, BlendRolloverCornerWalk? Corner);

/// <summary>Represents the current positions in the two classifications.</summary>
/// <param name="FirstInterval">The next interval on the first rail.</param>
/// <param name="SecondInterval">The next interval on the second rail.</param>
/// <param name="Corner">The corner walk that has priority over longitudinal parameter ordering.</param>
public readonly record struct BlendRolloverCursor(int FirstInterval, int SecondInterval, BlendRolloverCornerWalk? Corner = null);

/// <summary>Represents a recovery step before the new intersection geometry is solved.</summary>
/// <param name="First">The first rail's side decision.</param>
/// <param name="Second">The second rail's side decision.</param>
/// <param name="Next">The cursor for the next step.</param>
/// <param name="SplitHint">The parameter that orders the two rail ends, or null during a corner walk.</param>
/// <param name="IsFirst">Whether the search began at both initial intervals.</param>
/// <param name="IsLast">Whether the search reached a terminating step.</param>
public readonly record struct BlendRolloverStep(BlendRolloverSideChoice First, BlendRolloverSideChoice Second,
    BlendRolloverCursor Next, double? SplitHint, bool IsFirst, bool IsLast);

public sealed partial class Brep
{
    /// <summary>Orders the next side decisions of two blend rails in their common longitudinal chart.</summary>
    /// <param name="blend">The original blend support.</param>
    /// <param name="first">The first rail's classification and endpoint states.</param>
    /// <param name="second">The second rail's classification and endpoint states.</param>
    /// <param name="convexFillet">Whether the selected fillet sector passed its convexity test.</param>
    /// <param name="cursor">The current intervals and any pending corner, initially the default value.</param>
    /// <param name="step">The next side decisions and advancement on success.</param>
    /// <param name="tangencyToleranceRadians">The angular tangency tolerance in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels side selection.</param>
    /// <returns>True when there is a resolvable step at the cursor.</returns>
    /// <remarks>When two interval ends differ by less than 0.001, both rails advance using the first
    /// rail's split parameter as the hint. Otherwise the earlier end advances alone. A continuing
    /// corner walk takes precedence and emits a step without a longitudinal split hint.</remarks>
    /// <exception cref="ArgumentNullException">A required input is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face, interval, cursor, or angular tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryGetBlendRolloverStep(BSplineSurface blend, BlendRolloverSideSearch first, BlendRolloverSideSearch second,
        bool convexFillet, BlendRolloverCursor cursor, out BlendRolloverStep step, double tangencyToleranceRadians = .001,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(first.Analysis);
        ArgumentNullException.ThrowIfNull(second.Analysis);
        ValidateSectorAngle(tangencyToleranceRadians);
        ArgumentOutOfRangeException.ThrowIfNegative(cursor.FirstInterval);
        ArgumentOutOfRangeException.ThrowIfNegative(cursor.SecondInterval);
        cancellationToken.ThrowIfCancellationRequested();
        step = default;
        var firstParts = first.Analysis.Intervals;
        var secondParts = second.Analysis.Intervals;
        if (cursor.FirstInterval >= firstParts.Length || cursor.SecondInterval >= secondParts.Length)
            return false;
        var a = new BlendRolloverSideChoice(cursor.FirstInterval, null, false, false, false, cursor.Corner);
        if (firstParts.Length > 1 && !TryFindBlendRolloverSide(blend, first, a.IntervalIndex, convexFillet, out a,
                cursor.Corner, tangencyToleranceRadians, cancellationToken))
            return false;
        var b = new BlendRolloverSideChoice(cursor.SecondInterval, null, false, false, false, a.Corner);
        if (secondParts.Length > 1 && !TryFindBlendRolloverSide(blend, second, b.IntervalIndex, convexFillet, out b,
                a.Corner, tangencyToleranceRadians, cancellationToken))
            return false;
        var last = cursor.FirstInterval == firstParts.Length - 1 && cursor.SecondInterval == secondParts.Length - 1 ||
            firstParts.Length > 1 && a.Edge is null && a.IntervalIndex == firstParts.Length - 1 ||
            secondParts.Length > 1 && b.Edge is null && b.IntervalIndex == secondParts.Length - 1;
        double? hint = null;
        var nextA = a.IntervalIndex;
        var nextB = b.IntervalIndex;
        if (b.Corner is null)
        {
            var endA = firstParts[nextA].End.Parameter;
            var endB = secondParts[nextB].End.Parameter;
            if (Math.Abs(endA - endB) < .001)
            {
                hint = endA;
                nextA++;
                nextB++;
            }
            else if (endA < endB)
            {
                hint = endA;
                nextA++;
            }
            else
            {
                hint = endB;
                nextB++;
            }
        }
        var next = new BlendRolloverCursor(nextA, nextB, b.Corner);
        if (!last && next == cursor)
            return false;
        step = new(a, b, next, hint, cursor.FirstInterval == 0 && cursor.SecondInterval == 0, last);
        return true;
    }

    /// <summary>Finds the next side edge that an originally classified blend rail crosses.</summary>
    /// <param name="blend">The original blend surface, used to orient corner walks.</param>
    /// <param name="search">The original rail classification, UV curve, and endpoint states.</param>
    /// <param name="intervalIndex">The interval to begin at.</param>
    /// <param name="convexFillet">Whether the selected solver sector has passed its convexity test.</param>
    /// <param name="choice">The selected interval, side edge, and any continuing corner walk.</param>
    /// <param name="corner">A pending corner walk from a previous selection.</param>
    /// <param name="tangencyToleranceRadians">The angular tangency tolerance in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels side selection.</param>
    /// <returns>True when the current geometry resolves a decision, including a decision to skip an unresolved end.</returns>
    /// <exception cref="ArgumentNullException">A required input is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face, interval, or angular tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryFindBlendRolloverSide(BSplineSurface blend, BlendRolloverSideSearch search, int intervalIndex,
        bool convexFillet, out BlendRolloverSideChoice choice, BlendRolloverCornerWalk? corner = null,
        double tangencyToleranceRadians = .001, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        ArgumentNullException.ThrowIfNull(search);
        ArgumentNullException.ThrowIfNull(search.Rail);
        ArgumentNullException.ThrowIfNull(search.Rail.Curve);
        ArgumentNullException.ThrowIfNull(search.BlendParameters);
        ArgumentNullException.ThrowIfNull(search.Analysis);
        ValidateSectorAngle(tangencyToleranceRadians);
        if ((uint)search.Rail.Face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(search));
        var intervals = search.Analysis.Intervals;
        if ((uint)intervalIndex >= (uint)intervals.Length)
            throw new ArgumentOutOfRangeException(nameof(intervalIndex));
        if (corner is { } pending && !IsValidRolloverOccurrence(pending.Use))
            throw new ArgumentOutOfRangeException(nameof(corner));
        cancellationToken.ThrowIfCancellationRequested();
        choice = default;
        var trim = false;
        var tangent = false;
        var opposing = false;
        try
        {
            for (; intervalIndex < intervals.Length; intervalIndex++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var part = intervals[intervalIndex];
                if (intervalIndex == 0 && !search.StartProcessed && Outside(part.Start))
                    continue;
                var last = intervalIndex == intervals.Length - 1;
                var station = last ? part.Start : part.End;
                if (station.Classification.Edge is not { } edge)
                    return false;
                if (last && !search.EndProcessed && Outside(part.End))
                {
                    choice = new(intervalIndex, null, tangent, opposing, trim, corner);
                    return true;
                }
                if (!TryMeasureCliffTangency(edge, tangencyToleranceRadians, out tangent, out opposing) ||
                    !TryReadRolloverEdgeConvexity(edge, tangent, cancellationToken, out var convexSide))
                    return false;
                if (convexFillet == convexSide && (!tangent || opposing))
                {
                    trim = true;
                    if (!last)
                        continue;
                    choice = new(intervalIndex, null, tangent, opposing, trim, corner);
                    return true;
                }
                if (last)
                {
                    choice = new(intervalIndex, edge, tangent, opposing, trim, corner);
                    return true;
                }

                if (Outside(part.Midpoint) && part.Start.Classification.Edge is { } entry)
                {
                    if (corner is { } previous)
                    {
                        if (!TryStepRolloverCorner(previous.Use, previous.ReverseLoop, out var next, out var nextEdge))
                            return false;
                        if (tangent && !TryMeasureCliffTangency(nextEdge, tangencyToleranceRadians, out _, out opposing))
                            return false;
                        if (nextEdge != edge)
                        {
                            if (!TryPreviousRolloverUse(next, out var preceding))
                                return false;
                            choice = new(intervalIndex, nextEdge, tangent, opposing, trim, preceding);
                            return true;
                        }
                        corner = null;
                    }
                    else
                    {
                        var reversal = ReadRolloverEntryDirection(blend, search, entry, part);
                        if (reversal is null)
                            return false;
                        var visitsCorner = entry != edge || WrapsAroundClosedRolloverEdge(search.Rail, entry, part, reversal.Value);
                        if (visitsCorner)
                        {
                            var occurrence = ReadRolloverOccurrence(search.Rail.Face, entry);
                            if (occurrence is not { } original ||
                                !TryStepRolloverCorner(original, reversal.Value ^ original.IsUpper, out var next, out var nextEdge) ||
                                !TryMeasureCliffTangency(entry, tangencyToleranceRadians, out tangent, out opposing))
                                return false;
                            choice = new(intervalIndex, tangent ? nextEdge : entry, tangent, opposing, trim, next);
                            return true;
                        }
                    }
                }

                if (intervalIndex + 2 == intervals.Length && !search.EndProcessed && Outside(intervals[^1].End))
                {
                    choice = new(intervalIndex + 1, null, tangent, opposing, trim, corner);
                    return true;
                }
                choice = new(intervalIndex, edge, tangent, opposing, trim, null);
                return true;
            }
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }
        return false;

        static bool Outside(BrepFaceCurveStation station) => station.Classification.Location == BrepFacePointLocation.Outside;
    }

    private bool IsValidRolloverOccurrence(BrepEdgeUseReference use)
    {
        if ((uint)use.Face.Index >= (uint)_faces.Length)
            return false;
        var face = GetFace(use.Face);
        if ((uint)use.LoopIndex >= (uint)face.Loops.Length)
            return false;
        var loop = GetLoop(face.Loops[use.LoopIndex]);
        return (uint)use.TrimIndex < (uint)loop.TrimCount && loop.GetTrim(use.TrimIndex).IsReversed == use.IsUpper;
    }

    private bool TryReadRolloverEdgeConvexity(BrepEdgeId edge, bool stepOff, CancellationToken cancellationToken, out bool convex)
    {
        convex = false;
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || !TryReadRadialFaceSides(uses[0].Face, uses[1].Face, out var first, out var second,
                requireMaterial: true))
            return false;
        var a = IsRadialSectorConvex(uses[0], first, 10, stepOff: stepOff, cancellationToken: cancellationToken);
        var b = IsRadialSectorConvex(uses[1], second, 10, stepOff: stepOff, cancellationToken: cancellationToken);
        convex = a == true || b == true;
        return convex || a.HasValue && b.HasValue;
    }

    private bool? ReadRolloverEntryDirection(BSplineSurface blend, BlendRolloverSideSearch search, BrepEdgeId edge,
        BrepFaceCurveInterval part)
    {
        var parameter = part.Start.Parameter;
        var railPoint = search.Rail.Curve.Evaluate(parameter, part.Start.Side);
        var hit = ClosestPointOnEdge(edge, railPoint);
        if (hit is not { EdgeParameter: { } t } || !TryGetEdgeTangent(edge, t, out var tangent))
            return null;
        var uv = search.BlendParameters.Evaluate(parameter);
        var (_, _, across) = blend.EvaluateWithDerivatives(uv.X, uv.Y);
        if (uv.Y > blend.ActiveSurfaceBounds.V.Midpoint)
            across = across.Scale(-1);
        return across.TryNormalizeDirection(out var direction) ? direction.Dot(tangent) <= 0 : null;
    }

    private bool WrapsAroundClosedRolloverEdge(BlendRolloverRail rail, BrepEdgeId edge, BrepFaceCurveInterval part, bool reverse)
    {
        var original = GetEdge(edge);
        if (original.StartVertex is null || original.StartVertex != original.EndVertex)
            return false;
        var first = ClosestPointOnEdge(edge, rail.Curve.Evaluate(part.Start.Parameter, part.Start.Side));
        var second = ClosestPointOnEdge(edge, rail.Curve.Evaluate(part.End.Parameter, part.End.Side));
        return first is { EdgeParameter: { } from } && second is { EdgeParameter: { } to } &&
            (reverse ? from < to : from > to);
    }

    private BrepEdgeUseReference? ReadRolloverOccurrence(BrepFaceId face, BrepEdgeId edge)
    {
        foreach (var occurrence in GetRadialEdgeUses(edge))
            if (occurrence.Face == face)
                return occurrence;
        return null;
    }

    private bool TryStepRolloverCorner(BrepEdgeUseReference occurrence, bool reverseLoop, out BlendRolloverCornerWalk walk,
        out BrepEdgeId nextEdge)
    {
        walk = default;
        nextEdge = default;
        var loop = GetLoop(GetFace(occurrence.Face).Loops[occurrence.LoopIndex]);
        var trim = loop.GetTrim(occurrence.TrimIndex);
        if (trim.Edge is not { } id)
            return false;
        var uses = GetRadialEdgeUses(id);
        var index = uses.IndexOf(occurrence);
        if (uses.Length != 2 || index < 0)
            return false;
        var neighbor = uses[1 - index];
        var reverseNeighbor = neighbor.IsUpper == (trim.IsReversed ^ reverseLoop);
        if (!TryPreviousRolloverUse(new(neighbor, reverseNeighbor, default), out walk))
            return false;
        var edge = GetLoop(GetFace(walk.Use.Face).Loops[walk.Use.LoopIndex]).GetTrim(walk.Use.TrimIndex).Edge;
        if (edge is not { } selected)
            return false;
        nextEdge = selected;
        return true;
    }

    private bool TryPreviousRolloverUse(BlendRolloverCornerWalk current, out BlendRolloverCornerWalk preceding)
    {
        preceding = default;
        var u = current.Use;
        var loop = GetLoop(GetFace(u.Face).Loops[u.LoopIndex]);
        var i = (u.TrimIndex + loop.TrimCount + (current.ReverseLoop ? 1 : -1)) % loop.TrimCount;
        var trim = loop.GetTrim(i);
        if (trim.Edge is not { } edge)
            return false;
        var entity = GetEdge(edge);
        var end = trim.IsReversed ^ current.ReverseLoop ? entity.StartVertex : entity.EndVertex;
        if (end is not { } vertex)
            return false;
        preceding = new(u with { TrimIndex = i, IsUpper = trim.IsReversed }, current.ReverseLoop, vertex);
        return true;
    }
}
