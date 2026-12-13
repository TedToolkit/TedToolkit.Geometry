// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_geom/p4.rs::cap_gap and its BoundaryUvCurve failure from error/blend/set_up.rs.

namespace TedToolkit.Geometry;

/// <summary>The missing input when capping two boundary trims of a fillet face.</summary>
/// <param name="BoundaryIndex">Zero for the first boundary or one for the second.</param>
public sealed record BrepFilletMissingBoundaryUvCurve(int BoundaryIndex);

public static partial class ExactRoundBuilder
{
    /// <summary>Builds the model-space and UV curves that cap a gap between two directed fillet trims.</summary>
    /// <param name="surface">The fillet surface before its boundary loop has been closed.</param>
    /// <param name="first">The first directed trim in the surface's chart.</param>
    /// <param name="second">The second directed trim in the same chart.</param>
    /// <param name="caps">The directed cap segments, in the order in which to append them to the loop.</param>
    /// <param name="missing">The first missing UV boundary in traversal order on failure.</param>
    /// <remarks>Both trims contribute their oriented end. The first trim's direction chooses the U boundary.</remarks>
    public static bool TryCreateRoundEndCap(BSplineSurface surface, BrepTrim first, BrepTrim second,
        out RoundEndCapSegment[] caps, out BrepFilletMissingBoundaryUvCurve? missing)
    {
        ArgumentNullException.ThrowIfNull(surface);
        caps = [];
        missing = null;
        if (first.ParameterCurve is not { } a)
        {
            missing = new(0);
            return false;
        }
        if (second.ParameterCurve is not { } b)
        {
            missing = new(1);
            return false;
        }
        var from = OrientedEnd(a, first.IsReversed);
        var to = OrientedEnd(b, second.IsReversed);
        caps = CreateRoundEndCap(surface, from, to, atStart: first.IsReversed);
        return true;

        static Point2d OrientedEnd(ICurve3d curve, bool reversed)
        {
            var point = reversed ? curve.Evaluate(curve.DomainStart) : curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
            return new(point.X, point.Y);
        }
    }
}
