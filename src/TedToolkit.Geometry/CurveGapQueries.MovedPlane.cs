// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/query/curve_surface_gap.rs::plane_gap_bound,
// bilinear_net and plane_net_to_surface_bound.

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    // The planar projection of a positive-weight curve lies in the convex
    // hull of its projected controls. Retain the bilinear twist even when the
    // four corners look coplanar. A missed certificate falls back to bisection.
    internal static bool CoversBilinearGap(BSplineCurve curve, BSplineSurface support,
        double tolerance, double definitionGap, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        if (!double.IsFinite(tolerance) || !(definitionGap >= 0 && double.IsFinite(definitionGap)) ||
            !(curve.DomainStart < curve.DomainEnd && double.IsFinite(curve.DomainStart) && double.IsFinite(curve.DomainEnd)) ||
            support.DegreeU != 1 || support.DegreeV != 1 || support.ControlPoints.Length != 4 ||
            !IsClampedGapSpan(support.KnotsU) || !IsClampedGapSpan(support.KnotsV))
            return false;
        foreach (var weight in support.Weights)
            if (!(weight > 0 && weight == support.Weights[0]))
                return false;

        var corners = support.ControlPoints;
        var origin = new RoundedVector3d(corners[0]);
        var u = new RoundedVector3d(corners[2]) - origin;
        var v = new RoundedVector3d(corners[1]) - origin;
        var twist = (new RoundedVector3d(corners[3]) - new RoundedVector3d(corners[2])) - new RoundedVector3d(corners[1]) + origin;
        var normal = u.Cross(v);
        var squared = normal.Dot(normal);
        if (!(squared.Low > 0 && double.IsFinite(squared.High)))
            return false;

        var scale = normal.Length();
        var worst = 0d;
        var used = false;
        var knots = curve.Knots;
        for (var i = 0; i < curve.ControlPoints.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (knots[i] > curve.DomainEnd || knots[i + curve.Degree + 1] < curve.DomainStart)
                continue;
            // A jump at a knot cannot be crossed by the continuation solver.
            if (i > curve.Degree && knots[i] > curve.DomainStart && knots[i] < curve.DomainEnd &&
                knots[i] == knots[i + curve.Degree])
                return false;
            var site = new RoundedVector3d(curve.ControlPoints[i]);
            if (!curve.Weights.IsEmpty)
            {
                var w = curve.Weights[i];
                if (!(w > 0 && double.IsFinite(w)))
                    return false;
                site = site * w / w;
            }
            var offset = site - origin;
            if (!Inside(offset.Cross(v).Dot(normal) / squared) || !Inside(u.Cross(offset).Dot(normal) / squared))
                return false;
            var height = (RoundedInterval)normal.Dot(offset).Magnitude / scale;
            if (!double.IsFinite(height.High))
                return false;
            worst = Math.Max(worst, height.High);
            used = true;
        }

        var limit = ((RoundedInterval)worst + twist.Length().High + definitionGap).High;
        return used && double.IsFinite(limit) && limit <= tolerance;

        static bool Inside(RoundedInterval ratio) => ratio.Low >= 0 && ratio.High <= 1;
    }

    private static bool IsClampedGapSpan(ReadOnlySpan<double> knots) =>
        knots is [var a, var b, var c, var d] && a == b && b < c && c == d;

    // On the original affine plane both charts share their clock. Their
    // difference is the bilinear interpolation of the four corner errors.
    internal static double MovedPlaneGap(PlanarSurface3d plane, BSplineSurface form)
    {
        if (form.DegreeU != 1 || form.DegreeV != 1 || form.ControlPoints.Length != 4 ||
            !IsClampedGapSpan(form.KnotsU) || !IsClampedGapSpan(form.KnotsV))
            return double.PositiveInfinity;
        foreach (var weight in form.Weights)
            if (weight != 1)
                return double.PositiveInfinity;

        var worst = 0d;
        for (var i = 0; i < 4; i++)
        {
            var u = i < 2 ? form.DomainU.Start : form.DomainU.End;
            var v = i % 2 == 0 ? form.DomainV.Start : form.DomainV.End;
            var site = form.ControlPoints[i];
            var dx = Component(site.X, plane.Origin.X, plane.AxisU.X, plane.AxisV.X);
            var dy = Component(site.Y, plane.Origin.Y, plane.AxisU.Y, plane.AxisV.Y);
            var dz = Component(site.Z, plane.Origin.Z, plane.AxisU.Z, plane.AxisV.Z);
            worst = Math.Max(worst, new RoundedVector3d(dx, dy, dz).Length().High);

            // curve_surface_gap.rs::exact_corner_offset. Cancel the large
            // placement before rounding the much smaller residual outward.
            RoundedInterval Component(double point, double origin, double x, double y)
            {
                if (FloatingPointExpansion.TryProduct(u, x, out var a) &&
                    FloatingPointExpansion.TryProduct(v, y, out var b))
                {
                    var offset = FloatingPointExpansion.Subtract([point], [origin]);
                    offset = FloatingPointExpansion.Subtract(offset, a);
                    offset = FloatingPointExpansion.Subtract(offset, b);
                    RoundedInterval sum = default;
                    foreach (var term in offset)
                        sum += term;
                    if (double.IsFinite(sum.Low) && double.IsFinite(sum.High))
                        return sum;
                }
                return ((RoundedInterval)point - origin) - ((RoundedInterval)u * x + (RoundedInterval)v * y);
            }
        }
        return worst;
    }
}
