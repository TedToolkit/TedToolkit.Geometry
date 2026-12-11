// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SurfaceSurfaceFs::rollover_tolerance and its use by fillet_solver/p5/recovery.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Orders the next side decisions for two classified constant-offset fillet rails.</summary>
    /// <param name="blend">The original blend surface.</param>
    /// <param name="first">The classification and endpoint states of the first rail.</param>
    /// <param name="second">The classification and endpoint states of the second rail.</param>
    /// <param name="signedOffsets">The signed constant distances of the two support offsets.</param>
    /// <param name="convexFillet">Whether the fillet sector passed the convexity check.</param>
    /// <param name="cursor">The current positions in the two classifications.</param>
    /// <param name="step">The next rollover decision on success.</param>
    /// <param name="tangencyToleranceRadians">The solver's upper bound on a tangent turn, in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels side selection.</param>
    /// <remarks>The larger offset magnitude sets the maximum angle at which the offset sections can
    /// meet within the body's intersection tolerance, twice its stored model-space tolerance.</remarks>
    public bool TryGetBlendRolloverStep(BSplineSurface blend, BlendRolloverSideSearch first,
        BlendRolloverSideSearch second, (double First, double Second) signedOffsets, bool convexFillet,
        BlendRolloverCursor cursor, out BlendRolloverStep step, double tangencyToleranceRadians = .001,
        CancellationToken cancellationToken = default)
    {
        if (!double.IsFinite(signedOffsets.First) || !double.IsFinite(signedOffsets.Second))
            throw new ArgumentOutOfRangeException(nameof(signedOffsets));
        ValidateSectorAngle(tangencyToleranceRadians);
        var size = Math.Max(Math.Abs(signedOffsets.First), Math.Abs(signedOffsets.Second));
        var intersectionTolerance = 2 * Tolerance;
        var angle = intersectionTolerance > 0 && double.IsFinite(intersectionTolerance)
            ? BlendJoinGap.FirstOrderAngle(size, intersectionTolerance, tangencyToleranceRadians)
            : 0;
        return TryGetBlendRolloverStep(blend, first, second, convexFillet, cursor, out step, angle, cancellationToken);
    }
}
