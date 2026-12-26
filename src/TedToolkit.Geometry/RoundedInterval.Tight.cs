// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact identities and one-ulp operations in SolidCore's blend/fillet_section/interval.rs.

namespace TedToolkit.Geometry;

internal readonly partial record struct RoundedInterval
{
    internal bool IsFinite => double.IsFinite(Low) && double.IsFinite(High) && Low <= High;

    internal RoundedInterval TightAdd(RoundedInterval other)
    {
        if (!IsFinite || !other.IsFinite)
            return Whole;
        if (this == default)
            return other;
        return other == default ? this : TightOutward(Low + other.Low, High + other.High);
    }

    internal RoundedInterval TightSubtract(RoundedInterval other)
    {
        if (!IsFinite || !other.IsFinite)
            return Whole;
        if (Low == High && this == other)
            return default;
        return other == default ? this : TightOutward(Low - other.High, High - other.Low);
    }

    internal RoundedInterval TightMultiply(RoundedInterval other)
    {
        if (!IsFinite || !other.IsFinite)
            return Whole;
        if (this == default || other == default)
            return default;
        if (this == (RoundedInterval)1)
            return other;
        if (other == (RoundedInterval)1)
            return this;
        // Sign reversal is exact, including at subnormal endpoints. Widening
        // a negated homogeneous weight can hide a repeated root on a chart seam.
        if (this == (RoundedInterval)(-1d))
            return new(-other.High, -other.Low);
        if (other == (RoundedInterval)(-1d))
            return new(-High, -Low);
        return TightHull(Low * other.Low, Low * other.High, High * other.Low, High * other.High);
    }

    internal RoundedInterval TightDivide(RoundedInterval other)
    {
        if (!IsFinite || !other.IsFinite || (other.Low <= 0 && other.High >= 0))
            return Whole;
        if (this == default || other == (RoundedInterval)1)
            return this;
        if (Low == High && this == other)
            return 1;
        return TightHull(Low / other.Low, Low / other.High, High / other.Low, High / other.High);
    }

    internal static RoundedInterval InterpolateConvex(RoundedInterval a, RoundedInterval b, RoundedInterval fraction)
    {
        if (fraction == default || (a == b && fraction.Low >= 0 && fraction.High <= 1))
            return a;
        if (fraction == (RoundedInterval)1)
            return b;
        return ((RoundedInterval)1).TightSubtract(fraction).TightMultiply(a).TightAdd(fraction.TightMultiply(b));
    }

    private static RoundedInterval TightHull(double a, double b, double c, double d) =>
        TightOutward(Math.Min(Math.Min(a, b), Math.Min(c, d)), Math.Max(Math.Max(a, b), Math.Max(c, d)));

    private static RoundedInterval TightOutward(double low, double high) =>
        double.IsFinite(low) && double.IsFinite(high) ? Outward(low, high) : Whole;
}
