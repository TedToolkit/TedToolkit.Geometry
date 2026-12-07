// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Bounds the effect of storing remapped knots in the cover of surface/surface/p3.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static double MeasureCoverKnotRounding(BSplineSurface written, double u, double v)
    {
        if (!(double.IsFinite(u) && double.IsFinite(v)))
            return double.PositiveInfinity;
        if (u == 0 && v == 0)
            return 0;
        Interval weightRatio = 1;
        if (!written.Weights.IsEmpty)
        {
            var min = double.PositiveInfinity;
            var max = 0d;
            foreach (var weight in written.Weights)
            {
                min = Math.Min(min, weight);
                max = Math.Max(max, weight);
            }
            weightRatio = ((Interval)max).TightDivide(min);
        }
        // Pair each exact knot interval with its stored interval by a linear map.
        // At the paired parameter each de Boor blend changes by at most twice the
        // maximum knot drift divided by the smallest stored knot spacing.
        // Evaluating back at the unshifted parameter costs one more drift. The
        // difference in the distributions of controls adds over the de Boor levels
        // and the two axes. Normalizing the weighted distributions costs at most
        // twice the weight ratio times the control diameter.
        return CoverControlDiameter(written.ControlPoints).TightMultiply(weightRatio)
            .TightMultiply(6).TightMultiply(((Interval)u).TightAdd(v)).High;
    }

    private static double ReadKnotBlendDrift(ReadOnlySpan<double> knots, ReadOnlySpan<double> drift, int degree)
    {
        var change = 0d;
        var minGap = double.PositiveInfinity;
        for (var start = 0; start < knots.Length;)
        {
            var end = start + 1;
            while (end < knots.Length && knots[end] == knots[start])
                end++;
            change = Math.Max(change, drift[start]);
            // At a full interior knot the one-sided positions can differ. A
            // stationary break never separates the paired and original parameter.
            if (drift[start] != 0 && start > 0 && end < knots.Length && end - start > degree)
                return double.PositiveInfinity;
            if (end < knots.Length)
                minGap = Math.Min(minGap, ((Interval)knots[end]).TightSubtract(knots[start]).Low);
            start = end;
        }
        if (change == 0)
            return 0;
        return minGap > 0 && double.IsFinite(minGap) ?
            ((Interval)change).TightDivide(minGap).TightMultiply(degree).High : double.PositiveInfinity;
    }

    private static Interval CoverControlDiameter(ReadOnlySpan<Point3d> points)
    {
        var box = new Bounds3d(points[0]);
        foreach (var point in points[1..])
            box = box.Include(point);
        var min = box.Min;
        var max = box.Max;
        return ((Interval)max.X).TightSubtract(min.X).TightAdd(((Interval)max.Y).TightSubtract(min.Y))
            .TightAdd(((Interval)max.Z).TightSubtract(min.Z));
    }
}
