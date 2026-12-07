// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_BasisFindGlobalMax and N_BasisIDerivs in NL_BasisBasic.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

internal static partial class SplineBasis
{
    internal static double MaximumValue(ReadOnlySpan<double> knots, int degree, int index) =>
        MaximumValue(knots, degree, index, out _);

    private static double MaximumValue(ReadOnlySpan<double> knots, int degree, int index, out double location)
    {
        location = double.NaN;
        var support = knots.Slice(index, degree + 2);
        var tolerance = 1e-5 * (knots[^1] - knots[0]);
        if (degree == 1 || support[1] == support[degree] || tolerance is 0 or >= 1)
            return 1;

        Span<BasisJet> row = degree < 64 ? stackalloc BasisJet[degree + 1] : new BasisJet[degree + 1];
        var end = knots[^1];
        var stop = support[^1];
        var divisions = 10L * degree;
        var step = (stop - support[0]) / divisions;
        var right = support[0];
        var left = right;
        for (long i = 0; i <= divisions && right < stop; i++)
        {
            left = right;
            right = Math.Min(stop, right + step);
            if (right == left)
                return 1;
            if (EvaluateSingle(support, end, right, row).First < 0)
                break;
        }

        for (var attempt = 0; attempt < 20; attempt++)
        {
            var parameter = left + (right - left) / 2;
            for (var iteration = 0; iteration < 20; iteration++)
            {
                var jet = EvaluateSingle(support, end, parameter, row);
                if (Math.Abs(jet.First) < tolerance && jet.Value > tolerance)
                {
                    location = parameter;
                    return Math.Min(1, jet.Value);
                }

                parameter -= jet.First / jet.Second;
                if (!(support[0] < parameter && parameter < stop))
                    break;
            }

            step = (right - left) / 10;
            right = left;
            for (var i = 0; i < 10; i++)
            {
                left = right;
                right = Math.Min(stop, right + step);
                if (right == left)
                    return 1;
                if (EvaluateSingle(support, end, right, row).First < 0)
                    break;
            }
        }

        // Every B-spline basis value is bounded by one, including when its maximum search fails.
        return 1;
    }

    internal static void CubicSpanMaxima(ReadOnlySpan<double> knots, int index, Span<double> maxima)
    {
        const int degree = 3;
        var peak = MaximumValue(knots, degree, index, out var location);
        if (!double.IsFinite(location))
        {
            maxima.Fill(1);
            return;
        }

        var support = knots.Slice(index, degree + 2);
        Span<BasisJet> row = stackalloc BasisJet[degree + 1];
        for (var i = 0; i <= degree; i++)
        {
            var lower = support[i];
            var upper = support[i + 1];
            maxima[i] = lower <= location && location < upper ? peak :
                EvaluateSingle(support, knots[^1], upper <= location ? upper : lower, row).Value;
        }
    }

    internal static void ReadSpanExtrema(ReadOnlySpan<double> knots, int degree, int index,
        Span<double> minima, Span<double> maxima)
    {
        minima.Clear();
        maxima.Fill(1);
        var support = knots.Slice(index, degree + 2);
        if (degree == 1)
            return;
        if (support[1] == support[degree])
        {
            minima[1..degree].Fill(1);
            minima[0] = support[0] == support[1] ? 1 : 0;
            minima[degree] = support[degree] == support[degree + 1] ? 1 : 0;
            return;
        }
        var maximum = MaximumValue(knots, degree, index, out var location);
        if (!double.IsFinite(location))
            return;
        Span<BasisJet> row = degree < 64 ? stackalloc BasisJet[degree + 1] : new BasisJet[degree + 1];
        for (var i = 0; i <= degree; i++)
        {
            var lower = EvaluateSingle(support, knots[^1], support[i], row).Value;
            var upper = EvaluateSingle(support, knots[^1], support[i + 1], row).Value;
            minima[i] = Math.Min(lower, upper);
            maxima[i] = support[i] <= location && location < support[i + 1] ? maximum : Math.Max(lower, upper);
        }
    }

    private static BasisJet EvaluateSingle(ReadOnlySpan<double> support, double end, double parameter, Span<BasisJet> row)
    {
        for (var i = 0; i < row.Length; i++)
        {
            var inSpan = parameter == end
                ? support[i] < parameter && parameter <= support[i + 1]
                : support[i] <= parameter && parameter < support[i + 1];
            row[i] = new BasisJet(inSpan ? 1 : 0, 0, 0);
        }

        for (var order = 1; order < row.Length; order++)
        {
            for (var i = 0; i < row.Length - order; i++)
            {
                var left = row[i];
                var right = row[i + 1];
                var leftWidth = support[i + order] - support[i];
                var rightWidth = support[i + order + 1] - support[i + 1];
                var leftValue = leftWidth > 0 && left.Value != 0
                    ? left.Value * ((parameter - support[i]) / leftWidth) : 0;
                var rightValue = rightWidth > 0 && right.Value != 0
                    ? right.Value * ((support[i + order + 1] - parameter) / rightWidth) : 0;
                var first = (leftWidth > 0 ? left.Value / leftWidth : 0) -
                    (rightWidth > 0 ? right.Value / rightWidth : 0);
                var second = (leftWidth > 0 ? left.First / leftWidth : 0) -
                    (rightWidth > 0 ? right.First / rightWidth : 0);
                row[i] = new BasisJet(leftValue + rightValue, order * first, order * second);
            }
        }
        return row[0];
    }

    private readonly record struct BasisJet(double Value, double First, double Second);
}
