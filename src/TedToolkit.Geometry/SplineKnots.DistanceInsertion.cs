// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::InsertKnotsByDistance in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    private const double MinDistanceRefinementSpan = 1e-6;

    internal static double[] PlanDistanceInsertions(ReadOnlySpan<double> knots, int degree, double distance,
        Func<double, double, double> estimateLength, int maximumInsertions = int.MaxValue)
    {
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));

        var spans = new List<(double Lower, double Upper, int Count)>();
        var total = 0;
        var limit = Math.Min(Array.MaxLength - knots.Length, maximumInsertions);
        var lastActive = knots.Length - degree - 1;
        for (var i = degree; i < lastActive; i++)
        {
            var lower = knots[i];
            var upper = knots[i + 1];
            if (upper - lower < MinDistanceRefinementSpan)
                continue;

            var length = estimateLength(lower, upper);
            if (!double.IsFinite(length))
                throw new ArithmeticException("The span's estimated length exceeds the finite coordinate range.");
            var count = Math.Floor(length / distance);
            if (count > limit - total)
                throw new ArgumentOutOfRangeException(nameof(distance), "The estimated insertion count exceeds the refinement capacity.");
            if ((ulong)count > OrderedBits(upper) - OrderedBits(lower) - 1)
                throw new ArithmeticException("The span has too few distinct parameter values for the estimated insertions.");
            if (count == 0)
                continue;

            spans.Add((lower, upper, (int)count));
            total += (int)count;
        }

        if (total == 0)
            return [];
        var insertions = new double[total];
        var offset = 0;
        foreach (var span in spans)
        {
            FillEvenInsertions(span.Lower, span.Upper, insertions.AsSpan(offset, span.Count));
            offset += span.Count;
        }
        return insertions;
    }
}
