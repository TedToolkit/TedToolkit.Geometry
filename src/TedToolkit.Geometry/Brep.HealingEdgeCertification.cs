// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/heal_data/p2.rs::degenerate_edge and heal/tolerance_defects.rs::short_edge_bound.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Certifies the endpoint and modeled-curve geometry against the edge's stored tolerance.</summary>
    private bool TryReadCertifiedHealingDegenerateEdge(BrepEdge edge, CancellationToken cancellationToken,
        out Point3d point, out double bound)
    {
        point = default;
        bound = 0;
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || edge.Curve is null)
            return false;
        point = GetVertex(start).Point;
        if (start != end)
        {
            var last = GetVertex(end).Point;
            if (!CurveGapQueries.TryBoundPointDistance(point, last, out var separation) || !(separation <= edge.Tolerance))
                return false;
            point = HealingCollapseMidpoint(point, last);
        }
        // A native Line::from_points under SM_EFF_ZERO has a zero-width natural interval.
        // The bounded line enclosure requires positive width, even for a singleton query.
        if (!point.IsFinite || edge.Curve is LineSegment3d segment &&
            Math.Sqrt(segment.End.OffsetFrom(segment.Start).LengthSquared) < Line3d.EffectiveZero)
            return false;

        var pointBox = new Bounds3d(point);
        if (!edge.Curve.TryGetBoundsCover(edge.Interval, out var pieces, cancellationToken: cancellationToken))
            return false;
        foreach (var piece in pieces)
        {
            bound = Math.Max(bound, ClearanceSearch.UpperDistance(piece, pointBox));
            if (!(bound <= edge.Tolerance))
                return false;
        }

        // SolidCore's curve_to_point also encloses its two ends separately. This retains both
        // limits when an endpoint is exactly on a break or the authored end is unclamped.
        if (!edge.Curve.TryBoundDistanceToPoint(new(edge.Interval.Min), point, out var first) ||
            !edge.Curve.TryBoundDistanceToPoint(new(edge.Interval.Max), point, out var lastBound))
            return false;
        bound = Math.Max(bound, Math.Max(first, lastBound));
        return bound <= edge.Tolerance;
    }

    private static Point3d HealingCollapseMidpoint(Point3d a, Point3d b) =>
        new(0.5 * (a.X + b.X), 0.5 * (a.Y + b.Y), 0.5 * (a.Z + b.Z));
}
