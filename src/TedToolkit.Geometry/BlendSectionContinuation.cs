// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_section/continuation.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static class BlendSectionContinuation
{
    internal static bool TryGetThumbweight(HighOrderRoundSurface3d definition, ParameterInterval stations, out Interval weight)
    {
        if ((definition.Thumbweight ?? definition.PlanarRound?.Thumbweight) is { } constant)
        {
            weight = constant;
            return true;
        }
        return SplineSupportRoundChart.TryGetEqualAreaThumbweight(definition, stations, out weight);
    }

    internal static Interval GetGrowth(int sectionDegree, int splineDegree, Interval relativeExtension,
        (double Maximum, double Minimum) sectionWeights, ReadOnlySpan<double> sourceWeights, double continuedWeightFloor)
    {
        var maximum = sourceWeights.IsEmpty ? 1 : 0d;
        foreach (var weight in sourceWeights)
            maximum = Math.Max(maximum, weight);
        return GetGrowth(sectionDegree, splineDegree, relativeExtension, sectionWeights, maximum, continuedWeightFloor);
    }

    internal static Interval GetGrowth(int sectionDegree, int splineDegree, Interval relativeExtension,
        (double Maximum, double Minimum) sectionWeights, double maximumSourceWeight, double continuedWeightFloor)
    {
        if (!relativeExtension.IsFinite || !(continuedWeightFloor > 0))
            return new(0, double.PositiveInfinity);

        var t = relativeExtension.TightMultiply(2);
        var twice = t.TightMultiply(2);
        var value = t.TightAdd(1);
        var difference = t;
        // T_n(1+t) - T_(n-1)(1+t) grows by 2t T_n(1+t). The difference
        // recurrence uses only nonnegative terms and avoids cancellation near t=0.
        for (var i = 1; i < sectionDegree + splineDegree; i++)
        {
            difference = difference.TightAdd(twice.TightMultiply(value));
            value = value.TightAdd(difference);
        }

        return value.TightMultiply(sectionWeights.Maximum).TightMultiply(maximumSourceWeight)
            .TightDivide(continuedWeightFloor).TightDivide(sectionWeights.Minimum);
    }

    internal static (double Maximum, double Minimum) GetSectionWeights(int order, Interval source, Interval extended,
        Interval thumbweight)
    {
        if (order == 0)
            return (1, 1);
        if (order == 1)
        {
            var outside = Math.Max(0, Math.Max(WeightTerm(source.Low), WeightTerm(source.High)));
            var maximum = ((Interval)outside).TightMultiply(2).TightAdd(1).High;
            return (maximum, extended.Low < 1 && extended.High > 0 ? .5 : 1);
        }

        // W(t) = ((1-t)^(n+1) + t^(n+1)) (1-w+wt)^n (1-wt)^n.
        // The first term grows with distance from 1/2. Each linear factor
        // attains its bounds at the corners of the section and thumbweight box.
        var nearest = Math.Clamp(.5, extended.Low, extended.High);
        var (b0, c0) = GetLinearFactors(source, thumbweight);
        var (b1, c1) = GetLinearFactors(extended, thumbweight);
        if (!(b1.Low > 0 && c1.Low > 0))
            return (0, 0);
        // Evaluate both source endpoints to avoid depending on a rounded
        // comparison of the two distances from 1/2.
        var a0 = SectionBlend(source.Low).Hull(SectionBlend(source.High));
        var high = a0.TightMultiply(Power(b0.Magnitude, order)).TightMultiply(Power(c0.Magnitude, order));
        var low = SectionBlend(nearest).TightMultiply(Power(b1.Low, order)).TightMultiply(Power(c1.Low, order));
        return (high.High, low.Low);

        static double WeightTerm(double t) => ((Interval)t).TightMultiply(((Interval)t).TightSubtract(1)).High;

        Interval SectionBlend(Interval t) => Power(((Interval)1).TightSubtract(t), order + 1).TightAdd(Power(t, order + 1));
    }

    internal static bool HasPositiveWeights(double t, double thumbweight)
    {
        var (b, c) = GetLinearFactors(t, thumbweight);
        return b.Low > 0 && c.Low > 0;
    }

    private static (Interval B, Interval C) GetLinearFactors(Interval t, Interval w)
    {
        var a = ((Interval)1).TightSubtract(t);
        return (Bound(a), Bound(t));

        Interval Bound(Interval u) =>
            Value(u.Low, w.Low).Hull(Value(u.Low, w.High)).Hull(Value(u.High, w.Low)).Hull(Value(u.High, w.High));
        static Interval Value(double u, double weight) => ((Interval)1).TightSubtract(((Interval)weight).TightMultiply(u));
    }

    private static Interval Power(Interval value, int exponent)
    {
        Interval result = 1;
        for (var i = 0; i < exponent; i++)
            result = result.TightMultiply(value);
        return result;
    }
}
