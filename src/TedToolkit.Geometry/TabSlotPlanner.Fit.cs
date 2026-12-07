// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts check_slot and apart in SolidCore's tab_slot.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies the fit of a proposed slot in the receiving face's plane.</summary>
public enum TabSlotFit
{
    /// <summary>The slot clears the outer boundary and leaves the required material around every hole.</summary>
    Fits,
    /// <summary>The slot touches or escapes the outer boundary.</summary>
    AtEdge,
    /// <summary>The slot overlaps a hole or leaves too little material between the outlines.</summary>
    OverHole,
    /// <summary>Boundary placement or the distance could not be determined.</summary>
    Undecided,
}

/// <summary>The fit of a slot outline and a measured remaining web when a hole prevents the cut.</summary>
/// <param name="Fit">The fit classification.</param>
/// <param name="Web">The remaining width of material to the first obstructing hole, zero for containment.</param>
public readonly record struct TabSlotFitResult(TabSlotFit Fit, double? Web = null);

public static partial class TabSlotPlanner
{
    /// <summary>Checks an outline against the receiving face's outer boundary and holes.</summary>
    /// <param name="slot">The slot profile in the face's plane coordinates.</param>
    /// <param name="face">The receiving face's planar profile.</param>
    /// <param name="minimumLand">The finite minimum thickness of material beside a hole, greater than tolerance.</param>
    /// <param name="tolerance">The positive finite geometric tolerance.</param>
    /// <param name="cancellationToken">Cancels between boundary comparisons.</param>
    /// <returns>The planar fit, with the remaining web for the first obstructing hole.</returns>
    /// <exception cref="ArgumentNullException">The slot or face is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or minimum land is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static TabSlotFitResult CheckSlot(PlanarProfileRegion slot, PlanarProfileRegion face, double minimumLand,
        double tolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(slot);
        ArgumentNullException.ThrowIfNull(face);
        CheckLandTolerance(minimumLand, tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        var outline = slot.Outer;
        if (!outline.IsClosed(tolerance) || !face.Outer.IsClosed(tolerance) ||
            outline.GetPlacement(face.Outer, tolerance) is not { } placement)
            return new(TabSlotFit.Undecided);
        if (placement != PlanarLoopPlacement.Inside)
            return new(TabSlotFit.AtEdge);

        foreach (var hole in face.Holes.AsSpan())
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!hole.IsClosed(tolerance) || outline.GetNearestBoundaryDistance(hole, tolerance) is not { } web)
                return new(TabSlotFit.Undecided);
            if (web > tolerance)
            {
                var holds = outline.Contains(hole.Segments[0].Start);
                var held = hole.Contains(outline.Segments[0].Start);
                if (holds is null || held is null)
                    return new(TabSlotFit.Undecided);
                if (holds.Value || held.Value)
                    return new(TabSlotFit.OverHole, 0);
            }
            if (web < minimumLand - tolerance)
                return new(TabSlotFit.OverHole, web);
        }
        return new(TabSlotFit.Fits);
    }

    /// <summary>Finds the first pair of cut outlines with too little material between them.</summary>
    /// <param name="outlines">The planar outlines in the same coordinate frame.</param>
    /// <param name="minimumLand">The finite minimum material thickness, greater than tolerance.</param>
    /// <param name="tolerance">The positive finite geometric tolerance.</param>
    /// <param name="conflict">The first pair by increasing second index, or null if they are all separated.</param>
    /// <param name="cancellationToken">Cancels between comparisons.</param>
    /// <returns>True when all comparisons up to the reported result could be determined.</returns>
    /// <exception cref="ArgumentNullException">The outline list is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or minimum land is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryFindCutConflict(IReadOnlyList<PlanarProfileRegion> outlines, double minimumLand,
        double tolerance, out (int First, int Second)? conflict, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(outlines);
        CheckLandTolerance(minimumLand, tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        conflict = null;
        for (var j = 0; j < outlines.Count; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (outlines[j] is not { } right || !right.Outer.IsClosed(tolerance))
                return false;
            for (var i = 0; i < j; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = outlines[i].Outer;
                var b = right.Outer;
                if (a.GetPlacement(b, tolerance) is not { } ab)
                    return false;
                if (ab == PlanarLoopPlacement.Outside)
                {
                    if (b.GetPlacement(a, tolerance) is not { } ba)
                        return false;
                    if (ba == PlanarLoopPlacement.Outside)
                    {
                        if (a.GetNearestBoundaryDistance(b, tolerance) is not { } gap)
                            return false;
                        if (gap >= minimumLand - tolerance)
                            continue;
                    }
                }
                conflict = (i, j);
                return true;
            }
        }
        return true;
    }

    private static void CheckLandTolerance(double minimumLand, double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(minimumLand > tolerance && double.IsFinite(minimumLand)))
            throw new ArgumentOutOfRangeException(nameof(minimumLand));
    }
}
