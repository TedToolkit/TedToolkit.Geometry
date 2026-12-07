// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts is_clamped_sliver and Span::stretch in solidcore/src/intersect/surface_drop_lib/clamped_sliver.rs.

namespace TedToolkit.Geometry;

internal static class SurfaceDropClampedSpan
{
    internal static bool IsSliver(ReadOnlySpan<Point3d> polygon, Bounds2d domain, Vector2d uvTolerance,
        BSplineCurve source, ParameterInterval interval, double tolerance, bool atPole)
    {
        if (atPole || !(interval.Length > 0))
            return false;
        var moved = false;
        var clamped = Bounds2d.Empty;
        foreach (var point in polygon)
        {
            if (!point.IsFinite)
                return false;
            var uv = new Point2d(point.X, point.Y);
            var inside = domain.Clamp(uv);
            moved |= inside != uv;
            clamped = clamped.Include(inside);
        }
        if (!moved || ((RoundedInterval)clamped.Max.X - clamped.Min.X).High > uvTolerance.X ||
            ((RoundedInterval)clamped.Max.Y - clamped.Min.Y).High > uvTolerance.Y ||
            !source.TryGetCertifiedPieceBounds(interval, out var extent))
            return false;
        return (new RoundedVector3d(extent.Max) - new RoundedVector3d(extent.Min)).ScaledLength().High <= tolerance;
    }

    internal static BSplineCurve? TryStretch(ReadOnlySpan<Point3d> polygon, ParameterInterval interval,
        ParameterInterval expanded, BSplineCurve source, BSplineSurface surface, Bounds2d domain, double tolerance,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var extendsStart = expanded.Min < interval.Min && expanded.Max == interval.Max;
        var extendsEnd = expanded.Min == interval.Min && expanded.Max > interval.Max;
        if (!extendsStart && !extendsEnd)
            return null;
        foreach (var point in polygon)
            if (!point.IsFinite || !domain.Contains(new Point2d(point.X, point.Y)))
                return null;

        var start = expanded.Min;
        var end = expanded.Max;
        var guide = BSplineCurve.FromControlNet(3, polygon, [start, start, start, start, end, end, end, end]);
        return source.TryBoundLiftGap(guide, surface, out var gap, expanded, resolution: tolerance / 64,
            sufficientBound: tolerance, cancellationToken: cancellationToken) && gap <= tolerance ? guide : null;
    }
}
