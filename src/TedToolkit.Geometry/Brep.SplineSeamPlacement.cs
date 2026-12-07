// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts spline_seam_in_gap in solidcore/src/blend/chain_seams.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A proposed chart for moving a spline face seam away from selected edges.</summary>
/// <param name="Surface">The carrier with its seam moved to the midpoint of <paramref name="Gap"/>.</param>
/// <param name="Gap">The uncovered interval in the original chart.</param>
public sealed record BrepSplineSeamPlacement(BSplineSurface Surface, ParameterInterval Gap);

public sealed partial class Brep
{
    /// <summary>Proposes a smooth spline seam in a gap left by selected edges of a face.</summary>
    /// <param name="face">The spline face carrying the seam.</param>
    /// <param name="edges">Guide edges in this body. Edges outside the face do not constrain the gap.</param>
    /// <param name="axis">The closed parameter axis of the face carrier.</param>
    /// <param name="placement">The new carrier and its uncovered interval in the original chart.</param>
    /// <param name="cancellationToken">Cancels the trim queries.</param>
    /// <returns>True if all relevant trim curves can be bounded and an interior gap permits moving the smooth seam.</returns>
    /// <remarks>The query uses the body's model tolerance for closure and does not edit the face or its trim topology.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face, an edge ID or the axis is invalid.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public bool TryPlanSplineSeamInGap(BrepFaceId face, ReadOnlySpan<BrepEdgeId> edges, SurfaceParameterAxis axis,
        [NotNullWhen(true)] out BrepSplineSeamPlacement? placement, CancellationToken cancellationToken = default)
    {
        placement = null;
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireFaceForQuery(face);
        var support = source.NurbsForm;
        var domain = axis == SurfaceParameterAxis.U ? support.ActiveSurfaceBounds.U : support.ActiveSurfaceBounds.V;
        var occupied = new List<ParameterInterval>();
        foreach (var edge in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            RequireEdgeForQuery(edge);
            foreach (var use in GetRadialEdgeUses(edge))
            {
                if (use.Face != face)
                    continue;
                var trim = GetLoop(source.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                if (!CurveGapQueries.TryEncloseCurve(trim, new(trim.DomainStart, trim.DomainEnd), out var bounds))
                    return false;
                var range = axis == SurfaceParameterAxis.U ? bounds.X : bounds.Y;
                if (!(domain.Min <= range.Low && range.High <= domain.Max))
                    return false;
                occupied.Add(new(range.Low, range.High));
            }
        }

        occupied.Sort(static (a, b) => a.Min.CompareTo(b.Min));
        var reached = domain.Min;
        var gap = new ParameterInterval(reached);
        foreach (var range in occupied)
        {
            if (range.Min - reached > gap.Length)
                gap = new(reached, range.Min);
            reached = Math.Max(reached, range.Max);
        }

        if (!(domain.Min < gap.Min && gap.Length > 0 && gap.Max < domain.Max) ||
            !support.TryMoveSmoothSeam(axis, gap.Midpoint, Tolerance, out var shifted))
            return false;
        placement = new(shifted, gap);
        return true;
    }
}
