// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/polyline.rs::{polyline_point_at, polyline_fraction_at}.

namespace TedToolkit.Geometry;

public sealed partial class Polyline3d
{
    /// <summary>Reads the point at a fraction of the total distance along the polyline.</summary>
    /// <param name="fraction">The finite fraction, clamped to the interval from zero to one.</param>
    /// <returns>The point, or null if the fraction or total length is nonfinite or the polyline has zero length.</returns>
    /// <remarks>Use a saved length fraction to relocate a drawing leader after its edge changes.</remarks>
    public Point3d? GetPointAtLengthFraction(double fraction)
    {
        if (!double.IsFinite(fraction))
            return null;
        var total = ReadStationLength();
        if (!(total > 0 && double.IsFinite(total)))
            return null;

        var goal = total * Math.Clamp(fraction, 0, 1);
        var before = 0d;
        for (var i = 1; i < _points.Length; i++)
        {
            var start = _points[i - 1];
            var run = _points[i].OffsetFrom(start);
            var length = Math.Sqrt(run.LengthSquared);
            if (length > 0 && before + length >= goal)
                return start.Along(run, (goal - before) / length);
            before += length;
        }
        return _points[^1];
    }

    /// <summary>Locates a drawing leader pick on the polyline by cumulative length.</summary>
    /// <param name="pick">The resolved point in the same coordinate frame as the vertices.</param>
    /// <returns>The fraction from zero to one, or null for a stationary chain or an unresolved distance.</returns>
    /// <remarks>Equidistant projections prefer the earliest nonzero segment in traversal order.</remarks>
    public double? GetNearestLengthFraction(Point3d pick)
    {
        if (!pick.IsFinite)
            return null;
        var total = ReadStationLength();
        if (!(total > 0 && double.IsFinite(total)))
            return null;

        var before = 0d;
        var bestGap = double.PositiveInfinity;
        double? fraction = null;
        for (var i = 1; i < _points.Length; i++)
        {
            var start = _points[i - 1];
            var run = _points[i].OffsetFrom(start);
            var length = Math.Sqrt(run.LengthSquared);
            if (length > 0)
            {
                var along = Math.Clamp(pick.GetSignedProjection(start, run) / (length * length), 0, 1);
                var gap = Math.Sqrt(start.Along(run, along).OffsetFrom(pick).LengthSquared);
                if (double.IsNaN(gap))
                    return null;
                if (gap < bestGap)
                {
                    bestGap = gap;
                    fraction = (before + along * length) / total;
                }
            }
            before += length;
        }
        return fraction.HasValue ? Math.Clamp(fraction.Value, 0, 1) : null;
    }

    private double ReadStationLength()
    {
        var total = 0d;
        for (var i = 1; i < _points.Length; i++)
            total += Math.Sqrt(_points[i].OffsetFrom(_points[i - 1]).LengthSquared);
        return total;
    }
}
