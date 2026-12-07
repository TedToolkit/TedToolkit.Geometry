// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts certified_line_gap in boolean/merge/coincident_edges.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveProximity
{
    internal static bool TryBoundLineGap(ICurve3d first, ParameterInterval firstInterval, ICurve3d second,
        ParameterInterval secondInterval, bool reversed, CancellationToken cancellationToken, out double upperBound)
    {
        upperBound = double.PositiveInfinity;
        if (first is not (Line3d or LineSegment3d))
            (first, firstInterval, second, secondInterval) = (second, secondInterval, first, firstInterval);
        if (first is not (Line3d or LineSegment3d) || !HasContinuousTrace(second, secondInterval) ||
            !(firstInterval.Length > 0 && double.IsFinite(firstInterval.Length) &&
                secondInterval.Length > 0 && double.IsFinite(secondInterval.Length)))
            return false;
        if (!CertifiedCurveSegments.TryGetPoint(first, firstInterval.Min, SplineKnotSide.Right, out var a) ||
            !CertifiedCurveSegments.TryGetPoint(first, firstInterval.Max, SplineKnotSide.Left, out var b) ||
            !CertifiedCurveSegments.TryReadProfile(second, secondInterval, out var spans) ||
            !CertifiedCurveSegments.TryGetPoint(second, secondInterval.Min, SplineKnotSide.Right, out var start) ||
            !CertifiedCurveSegments.TryGetPoint(second, secondInterval.Max, SplineKnotSide.Left, out var end))
            return false;

        var chord = b - a;
        if (!(chord.ScaledLength().Low > 0))
            return false;
        var direction = Center(chord);
        if (!direction.TryNormalizeDirection(out var unit))
            return false;
        var length = direction.Length;
        var hullGap = 0d;
        foreach (var span in spans)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var control in span)
            {
                var fromStart = control.Project() - a;
                var t = Math.Clamp(Center(fromStart).Dot(unit) / length, 0d, 1d);
                if (!double.IsFinite(t))
                    return false;
                // The selected fraction names a point on the exact segment even when the foot is rounded.
                hullGap = Math.Max(hullGap, (fromStart - chord * t).ScaledLength().High);
            }
        }

        if (reversed)
            (start, end) = (end, start);
        var endGap = Math.Max((start - a).ScaledLength().High, (end - b).ScaledLength().High);
        // Convex distance bounds the curve's directed gap by the control hull.
        // Its continuous projection covers the segment between the projected curve ends.
        // The uncovered segment ends are within twice the endpoint gap of their paired curve ends.
        var bound = ((Interval)hullGap + (Interval)2 * endGap).High;
        if (!double.IsFinite(bound))
            return false;
        upperBound = bound;
        return true;

        static Vector3d Center(RoundedVector3d enclosure) =>
            new(double.Lerp(enclosure.X.Low, enclosure.X.High, .5),
                double.Lerp(enclosure.Y.Low, enclosure.Y.High, .5), double.Lerp(enclosure.Z.Low, enclosure.Z.High, .5));

        static bool HasContinuousTrace(ICurve3d curve, ParameterInterval interval)
        {
            if (curve is BSplineCurve spline)
            {
                foreach (var knot in spline.Knots)
                    if (interval.Min < knot && knot < interval.Max && spline.HasPointQueryBreak(knot))
                        return false;
                return true;
            }
            return curve is Line3d or LineSegment3d or Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d or Hyperbola3d or Parabola3d;
        }
    }
}
