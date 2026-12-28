// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/face/p2.rs::fix_uv_trim_curves and keep_trim_covered.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Closes a small UV gap between two consecutive trim ends at their shared vertex.</summary>
    /// <param name="current">The trim following the joint in the face's natural loop order.</param>
    /// <param name="body">The edited snapshot on success, or this snapshot when the joint could not be edited.</param>
    /// <param name="certifyGeometry">Use whole-curve bounds for tolerance increases. When false, twice the
    /// sampled gap may cover an edit and the whole-curve check remains the fallback.</param>
    /// <param name="cancellationToken">Cancels projection and gap checks.</param>
    /// <returns>True when both trims were seated at the projected vertex.</returns>
    /// <remarks>Handles regular joints of distinct edges with clamped polynomial trims that can be
    /// seated by moving just the end poles. The UV gap must be at least 1e-13 and at most one twentieth
    /// of the smaller chart extent. Edge and endpoint tolerances can grow but never shrink.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face, loop or trim index is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryFixUvTrimCurves(BrepEdgeUseReference current, out Brep body, bool certifyGeometry = true,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        body = this;
        var face = RequireFaceForQuery(current.Face);
        if ((uint)current.LoopIndex >= face.Loops.Length)
            throw new ArgumentOutOfRangeException(nameof(current));
        var id = face.Loops[current.LoopIndex];
        var loop = GetLoop(id);
        var index = current.TrimIndex;
        if ((uint)index >= loop.TrimCount)
            throw new ArgumentOutOfRangeException(nameof(current));

        var previous = (index + loop.TrimCount - 1) % loop.TrimCount;
        var outgoing = loop.GetTrim(index);
        var incoming = loop.GetTrim(previous);
        if (outgoing.Edge is not { } outEdge || incoming.Edge is not { } inEdge || inEdge == outEdge ||
            !CanSeat(outgoing, outEdge) || !CanSeat(incoming, inEdge) ||
            ReadFaceVertexUse(loop, index, reversed: false) is not { } joint)
            return false;
        var prior = GetEdge(inEdge);
        if ((incoming.IsReversed ? prior.StartVertex : prior.EndVertex) != joint)
            return false;

        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var gap = EvaluateParameterTrim(outgoing, 0).DistanceTo(EvaluateParameterTrim(incoming, 1));
        if (!(gap >= 1e-13 && gap <= domain.MinimumLength / 20) ||
            !TryProjectFaceVertexUse(face, loop, reversed: false, index, out var projection, cancellationToken))
            return false;

        var target = domain.Clamp(projection.Parameters);
        if (!TrySeatNativeSweepTrimEnd(outgoing, surface, target, atStart: !outgoing.IsReversed, out var next) ||
            !TrySeatNativeSweepTrimEnd(incoming, surface, target, atStart: incoming.IsReversed, out var last))
            return false;

        BrepEdge[]? edges = null;
        BrepVertex[]? vertices = null;
        CoverEditedTrim(face, outEdge, outgoing, next, ref edges, ref vertices, certifyGeometry, cancellationToken);
        CoverEditedTrim(face, inEdge, incoming, last, ref edges, ref vertices, certifyGeometry, cancellationToken);
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        trims[index] = next;
        trims[previous] = last;
        var loops = (BrepLoop[])_loops.Clone();
        loops[id.Index] = new(trims, loop.Vertex);
        body = new(vertices ?? _vertices, edges ?? _edges, loops, _faces, _shells, _regions, _authoredRadialUses,
            tolerance: Tolerance);
        return true;

        bool CanSeat(BrepTrim trim, BrepEdgeId id)
        {
            var curve = trim.ParameterCurve;
            var edge = GetEdge(id);
            return curve is BSplineCurve or BSplineCurve2d or LineSegment3d &&
                curve.DomainStart == edge.Interval.Min && curve.DomainEnd == edge.Interval.Max;
        }
    }

    // A missing scan is not a zero gap. A failed raise also falls through to the certified
    // decision, which may still prove coverage when twice the old sample exceeds its zone.
    private bool TrySampleEditedTrimTolerance(BrepFace face, BrepEdge edge, double tolerance,
        ICurve3d before, ICurve3d after, CancellationToken cancellationToken, out double result)
    {
        result = tolerance;
        if (!TrySampleTrimGap(face, edge, after, out var edited, cancellationToken))
            return false;
        var need = 2 * edited.Maximum;
        if (need <= tolerance)
            return true;
        if (!TrySampleTrimGap(face, edge, before, out var original, cancellationToken) ||
            !(2 * original.Maximum <= tolerance) || IsEdgeToleranceTooWide(need))
            return false;

        result = need;
        return true;
    }
}
