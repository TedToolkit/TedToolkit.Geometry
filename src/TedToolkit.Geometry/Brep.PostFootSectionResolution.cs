// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend_corner/separate_ends.rs::check_resolution at an original cardinal opening.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryReadPostFootSectionResolution(BrepEdgeRound first, BrepEdgeRound second, BrepBlendRunOutKind kind,
        double tolerance, CancellationToken token,
        out (BrepEdgeId Edge, double PhysicalWidth, double Zone, BrepRoundTooSmallRefusal? RoundRefusal) resolution)
    {
        resolution = default;
        token.ThrowIfCancellationRequested();
        if (!(Tolerance > 0 && double.IsFinite(Tolerance) && tolerance > 0 && double.IsFinite(tolerance)) ||
            kind is not (BrepBlendRunOutKind.Round or BrepBlendRunOutKind.Chamfer) ||
            !TryPreparePostFootEndGeometryCore(first, second, tolerance, token, measureRimLimit: true, measureResolution: true,
                out var geometry, out var limit) || limit.Placed ||
            !(limit.Radius > tolerance && limit.Radius < first.Radius))
            return false;

        // The original pair order in separate_ends/selection.rs is the source edge-list order.
        var earlier = first.Edge.Index < second.Edge.Index ? first.Edge : second.Edge;
        var later = earlier == first.Edge ? second.Edge : first.Edge;
        BrepRoundTooSmallRefusal? round = null;
        if (kind == BrepBlendRunOutKind.Round)
        {
            if (!ExactRoundBuilder.TryReadPostFootSectionRoundRefusal(this, new(earlier, limit.Radius), token, out round) ||
                !round.HasValue &&
                (!ExactRoundBuilder.TryReadPostFootSectionRoundRefusal(this, new(later, limit.Radius), token, out round) || !round.HasValue))
                return false;
        }
        else if (!(limit.Radius < 8 * Tolerance * (1 - 1e-6)))
        {
            return false;
        }

        // Prove the real swept region on the source, including obstructions. This contract
        // reports geometry at the limiting width without attempting to publish that section.
        if (!TryCertifyPostFootEndCorridor(geometry, tolerance, token, out _))
            return false;
        token.ThrowIfCancellationRequested();
        resolution = (round?.Edge ?? earlier, limit.Radius, round?.Tolerance ?? Tolerance, round);
        return true;
    }
}

public static partial class ExactRoundBuilder
{
    internal static bool TryReadPostFootSectionRoundRefusal(Brep body, BrepEdgeRound width, CancellationToken token,
        out BrepRoundTooSmallRefusal? refusal) =>
        TryReadPlanarRoundResolution(body, width, requireTrimProof: true, token, out refusal);
}
