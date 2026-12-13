// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports solidcore-step/src/assembly/tracked.rs::followed's final spline assembly.

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    private static BSplineCurve2d? WriteNativeRetrackedSpline(List<TrackNode> nodes)
    {
        const int maximumSplinePoints = 4096;
        var controlCount = 2 * nodes.Count;
        if (nodes.Count < 2 || controlCount > maximumSplinePoints)
            return null;

        var controls = new Point2d[controlCount];
        var knots = new double[controlCount + 4];
        var first = nodes[0];
        var last = nodes[^1];
        controls[0] = first.Uv;
        controls[^1] = last.Uv;
        knots.AsSpan(0, 4).Fill(first.T);
        knots.AsSpan(knots.Length - 4).Fill(last.T);

        for (var i = 1; i < nodes.Count; i++)
        {
            var a = nodes[i - 1];
            var b = nodes[i];
            var h = b.T - a.T;
            controls[2 * i - 1] = new(a.Uv.X + h * a.Slope.X / 3, a.Uv.Y + h * a.Slope.Y / 3);
            controls[2 * i] = new(b.Uv.X - h * b.Slope.X / 3, b.Uv.Y - h * b.Slope.Y / 3);
            if (i < nodes.Count - 1)
                knots[2 * i + 2] = knots[2 * i + 3] = b.T;
        }

        return controls.All(IsFinite) ? new BSplineCurve2d(3, controls, knots) : null;
    }
}
