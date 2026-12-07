// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts seam_nodes in solidcore-tess/src/mesher/seam.rs.

namespace TedToolkit.Geometry.Tess;

internal static class PeriodicSeamSampling
{
    private const int MaximumNodes = 4096;

    internal static double[] Interior(double bottom, double top, Func<double, double, double, bool> isFine)
    {
        var nodes = new List<double>();
        var pending = new Stack<(double Start, double End)>();
        pending.Push((bottom, top));
        while (pending.TryPop(out var interval))
        {
            var (a, b) = interval;
            var middle = double.Lerp(a, b, .5);
            // Accepted interior nodes, pending interval ends, and the two endpoints count against the same cap.
            if (nodes.Count + pending.Count + 2 < MaximumNodes && middle > a && middle < b &&
                b - a > 1e-12 * (1 + Math.Abs(a)) && !isFine(a, middle, b))
            {
                pending.Push((middle, b));
                pending.Push((a, middle));
            }
            else if (b != top)
                nodes.Add(b);
        }
        return [.. nodes];
    }
}
