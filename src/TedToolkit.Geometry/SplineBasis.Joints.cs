// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/nurbs/knots.rs::joints.

namespace TedToolkit.Geometry;

internal static partial class SplineBasis
{
    public static double[] FindJoints(ReadOnlySpan<double> knots, int degree, double start, double end)
    {
        var joints = new List<double>();
        for (var first = 0; first < knots.Length;)
        {
            var knot = knots[first];
            if (knot >= end)
                break;
            var next = first + 1;
            while (next < knots.Length && knots[next] == knot)
                next++;
            if (knot > start && knot < end && next - first >= degree)
                joints.Add(knot);
            first = next;
        }
        return joints.ToArray();
    }
}
