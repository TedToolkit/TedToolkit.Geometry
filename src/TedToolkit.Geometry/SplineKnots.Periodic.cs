// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/knots.rs::is_periodic and clamped_uniform.

namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    /// <summary>Tests the unclamped knot repetitions of a periodic B-spline.</summary>
    /// <param name="knots">The expanded knots, including exterior knots.</param>
    /// <param name="degree">The polynomial degree, from one through 17.</param>
    /// <returns>True when the knots one control period apart differ by the domain width within roundoff.</returns>
    public static bool IsPeriodic(ReadOnlySpan<double> knots, int degree) => GetKnotPeriod(knots, degree) > 0;

    internal static int GetKnotPeriod(ReadOnlySpan<double> knots, int degree)
    {
        if (degree is < 1 or > 17)
            return 0;
        var count = knots.Length - 2 * degree - 1;
        if (count <= 0 || !(knots[0] < knots[degree]))
            return 0;
        var width = knots[count + degree] - knots[degree];
        if (!(width > 0 && double.IsFinite(width)))
            return 0;
        var largest = 0d;
        foreach (var knot in knots)
        {
            if (!double.IsFinite(knot))
                return 0;
            largest = Math.Max(largest, Math.Abs(knot));
        }

        const double scale = 8 * 2.2204460492503131e-16;
        var tolerance = scale * largest + scale * width;
        for (var i = 0; i <= 2 * degree; i++)
            if (!(Math.Abs(knots[i + count] - knots[i] - width) <= tolerance))
                return 0;
        return count;
    }

    internal static double[] CreateUniformClamped(int count, int degree)
    {
        var knots = new double[checked(count + degree + 1)];
        var spans = count - degree;
        for (var i = 1; i < spans; i++)
            knots[degree + i] = i / (double)spans;
        knots.AsSpan(count).Fill(1);
        return knots;
    }
}
