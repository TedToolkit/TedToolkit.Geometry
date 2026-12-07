// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ring-torus seam edit in solidcore/src/offset/shell_seams.rs and topology/brep/seam_turn.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Moves a ring-torus band's sweep seam to a new meridian.</summary>
    /// <param name="face">The toroidal band face in this solid.</param>
    /// <param name="radialDirection">A finite direction whose projection perpendicular to the torus axis is nonzero.</param>
    /// <param name="body">The reparameterized snapshot on success. Otherwise, the input snapshot.</param>
    /// <param name="cancellationToken">Cancels angular lookup and the boundary rebuild.</param>
    /// <returns>True when the seam moved and the edited solid passed topology validation.</returns>
    /// <remarks>Supports a full sweep on a labeled ring torus with a single periodic trim direction.</remarks>
    /// <inheritdoc cref="TryMoveCylindricalBandSeam" path="/exception"/>
    public bool TryMoveToroidalBandSeam(BrepFaceId face, Vector3d radialDirection, out Brep body,
        CancellationToken cancellationToken = default)
    {
        var source = RequireFaceForQuery(face);
        if (!radialDirection.TryNormalizeDirection(out var direction))
            throw new ArgumentException("Supply a finite nonzero direction.", nameof(radialDirection));
        cancellationToken.ThrowIfCancellationRequested();
        body = this;
        if (source.SurfaceLabel is not TorusFaceLabel torus || !(torus.MajorRadius > torus.MinorRadius && torus.MinorRadius > 0) ||
            !IsManifoldSolid || !TryReadTorusShellSweep(source, torus.Frame, out var alongU))
            return false;
        var hasSeam = false;
        foreach (var edge in GetFaceEdgeIds(face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!IsShellBandSeam(face, edge))
                continue;
            if (!IsTorusShellMeridian(source, edge, alongU))
                return false;
            hasSeam = true;
        }
        if (!hasSeam)
            return false;

        var swapped = !alongU;
        var chart = swapped ? source.Surface.SwapUV() : source.Surface;
        if (ReadBandSeamParameter(chart, torus.Frame, direction, constantRadius: null) is not { } parameter)
            return false;
        try
        {
            if (chart.MoveClosedUSeam(parameter) is not { } turned ||
                MoveBandSeamAcrossRimCutouts(face, torus.Frame, chart, turned, swapped, parameter, cancellationToken) is not { } moved)
                return false;
            body = moved.MatchSewnTrimIntervals(moved.GetFaceEdgeIds(face).ToHashSet(), cancellationToken, makePortable: true);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }
}
