// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p3.rs::brute_force for sampled STEP trims that cover the full source interval.

using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool TryRecoverNativeStepPointDrop(BSplineCurve curve, ParameterInterval interval,
        double edgeAllowance, bool providerHasRationalNet, [NotNullWhen(true)] out BSplineCurve2d? result)
    {
        const int segments = 100;
        result = null;
        var chart = ActiveSurfaceBounds;
        var spacing = 1e-6 * (Math.Sqrt(chart.Width * chart.Width + chart.Height * chart.Height) + 1);
        var periodU = IsClosed(SurfaceParameterAxis.U, chart) ? chart.Width : 0;
        var periodV = IsClosed(SurfaceParameterAxis.V, chart) ? chart.Height : 0;
        var points = new List<Point2d>(segments + 1);
        var times = new List<double>(segments + 1);
        for (var i = 0; i <= segments; i++)
        {
            var t = interval.Evaluate(i / (double)segments);
            var target = curve.Evaluate(t, SplineKnotSide.Left);
            if (!TryReadNativeStepMinimizeFeet(target, chart, edgeAllowance, providerHasRationalNet, out var feet))
                return false;
            var point = feet[0];
            if (points.Count > 0)
            {
                var previous = points[^1];
                point = new(Lift(point.X, previous.X, periodU), Lift(point.Y, previous.Y, periodV));
                var du = point.X - previous.X;
                var dv = point.Y - previous.Y;
                if (!(Math.Sqrt(du * du + dv * dv) > spacing))
                    continue;
            }
            points.Add(point);
            times.Add(t);
        }

        if (times[0] != interval.Min || times[^1] != interval.Max)
            return false;
        result = SurfaceParameterCurves.InterpolateNativePointDrop(CollectionsMarshal.AsSpan(points), CollectionsMarshal.AsSpan(times));
        return result is not null && result.DomainStart == interval.Min && result.DomainEnd == interval.Max;

        static double Lift(double x, double previous, double period) =>
            period > 0 ? x - Math.Round((x - previous) / period, MidpointRounding.AwayFromZero) * period : x;
    }
}
