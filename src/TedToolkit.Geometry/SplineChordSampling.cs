// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvEvalEvenSpacedPts in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

internal static class SplineChordSampling
{
    private const int IterationLimit = 50;

    internal static (CurveSample3d[] Samples, double RelativeChordError) Sample(double domainStart, double domainEnd,
        double startParameter, double endParameter, int segmentCount, double relativeTolerance,
        Func<double, SplineKnotSide, Point3d> evaluate)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(segmentCount, 2);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(segmentCount, Array.MaxLength);
        if (!(domainStart <= startParameter && startParameter <= domainEnd))
            throw new ArgumentOutOfRangeException(nameof(startParameter));
        if (!(domainStart <= endParameter && endParameter <= domainEnd))
            throw new ArgumentOutOfRangeException(nameof(endParameter));
        if (!(relativeTolerance >= 0 && double.IsFinite(relativeTolerance)))
            throw new ArgumentOutOfRangeException(nameof(relativeTolerance));

        var reversed = startParameter > endParameter;
        var lower = Math.Min(startParameter, endParameter);
        var upper = Math.Max(startParameter, endParameter);
        if (lower < upper && !SplineKnots.HasInteriorParameterCapacity(lower, upper, segmentCount - 1))
            throw new ArithmeticException("The interval has too few distinct parameters for the requested samples.");

        var result = new CurveSample3d[segmentCount + 1];
        if (startParameter == endParameter)
        {
            var point = evaluate(startParameter, SplineKnotSide.Right);
            if (!point.IsFinite)
                throw new ArithmeticException("The sampled point is outside the finite coordinate range.");
            result.AsSpan().Fill(new(startParameter, point));
            return (result, 0);
        }

        var current = new double[result.Length];
        var next = new double[result.Length];
        current[0] = next[0] = lower;
        current[^1] = next[^1] = upper;
        SplineKnots.FillEvenInsertions(lower, upper, current.AsSpan(1, segmentCount - 1));
        var points = new Point3d[result.Length];
        points[0] = evaluate(lower, SplineKnotSide.Right);
        points[^1] = evaluate(upper, SplineKnotSide.Left);
        var chords = new double[segmentCount];
        var cumulative = new double[result.Length];
        var bestError = double.PositiveInfinity;
        for (var iteration = 0; iteration < IterationLimit; iteration++)
        {
            for (var i = 1; i < segmentCount; i++)
                points[i] = evaluate(current[i], SplineKnotSide.Right);

            var average = MeasureChords(points, chords, cumulative);
            var error = 0d;
            if (average > 0)
                foreach (var chord in chords)
                    error = Math.Max(error, Math.Abs(chord - average) / average);

            if (error < bestError)
            {
                for (var i = 0; i < result.Length; i++)
                    result[i] = new(current[i], points[i]);
                bestError = error;
            }
            if (bestError <= relativeTolerance || iteration + 1 == IterationLimit)
                break;

            Redistribute(current, next, cumulative, average);
            SplineKnots.FitInteriorParameters(lower, upper, next.AsSpan(1, segmentCount - 1));
            if (current.AsSpan().SequenceEqual(next))
                break;
            (current, next) = (next, current);
        }

        if (reversed)
            Array.Reverse(result);
        return (result, bestError);
    }

    private static double MeasureChords(ReadOnlySpan<Point3d> points, Span<double> chords, Span<double> cumulative)
    {
        var largest = 0d;
        for (var i = 0; i < chords.Length; i++)
        {
            chords[i] = points[i + 1].OffsetFrom(points[i]).Length;
            largest = Math.Max(largest, chords[i]);
        }
        if (!double.IsFinite(largest))
        {
            // The common factor cancels in the residual and cumulative interpolation.
            // Scale before subtraction when the chord itself cannot fit in a double.
            largest = 0;
            for (var i = 0; i < chords.Length; i++)
            {
                var a = points[i];
                var b = points[i + 1];
                var scaled = new Vector3d(b.X * .25 - a.X * .25, b.Y * .25 - a.Y * .25, b.Z * .25 - a.Z * .25);
                chords[i] = scaled.Length;
                largest = Math.Max(largest, chords[i]);
            }
            if (!double.IsFinite(largest))
                throw new ArithmeticException("A chord could not be measured between finite curve samples.");
        }
        if (largest == 0)
            return 0;

        for (var i = 0; i < chords.Length; i++)
        {
            chords[i] /= largest;
            cumulative[i + 1] = cumulative[i] + chords[i];
        }
        return cumulative[^1] / chords.Length;
    }

    private static void Redistribute(ReadOnlySpan<double> current, Span<double> next, ReadOnlySpan<double> cumulative, double average)
    {
        var chord = 1;
        for (var i = 1; i < current.Length - 1; i++)
        {
            var desired = i * average;
            while (cumulative[chord] < desired)
                chord++;
            var fraction = (desired - cumulative[chord - 1]) / (cumulative[chord] - cumulative[chord - 1]);
            next[i] = current[chord - 1] + fraction * (current[chord] - current[chord - 1]);
        }
    }
}
