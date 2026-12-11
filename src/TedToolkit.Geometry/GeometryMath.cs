// SPDX-FileCopyrightText: Copyright (c) 2026 the solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the scalar operations in SolidCore math/det.rs that differ from the .NET primitives.

namespace TedToolkit.Geometry;

/// <summary>Floating-point functions used by SolidCore geometry in addition to the standard .NET math functions.</summary>
public static class GeometryMath
{
    /// <summary>Returns exp(x) − 1, preserving small differences and signed zero.</summary>
    public static double ExpMinusOne(double x)
    {
        if (1 + Math.Abs(x) == 1)
            return x;
        if (Math.Abs(x) > .5)
            return Math.Exp(x) - 1;
        // exp(x) - 1 = 2 exp(x/2) sinh(x/2).
        var half = x * .5;
        return 2 * Math.Sinh(half) * Math.Exp(half);
    }

    /// <summary>Returns ln(1 + x), preserving small differences and signed zero.</summary>
    public static double LogOnePlus(double x)
    {
        var sum = 1 + x;
        if (sum == 1)
            return x;
        if (sum <= 0 || !double.IsFinite(sum) || sum == x)
            return Math.Log(sum);
        // sum − 1 recovers the argument actually seen by Log. Correct its rounding against x.
        return Math.Log(sum) * (x / (sum - 1));
    }

    /// <summary>Returns ln(x) / ln(base), including the IEEE results for bases zero and one.</summary>
    public static double Log(double x, double @base) => Math.Log(x) / Math.Log(@base);

    /// <summary>Raises a base to a signed 32-bit integer power by repeated squaring.</summary>
    public static double IntegerPower(double x, int exponent)
    {
        uint power = (uint)Math.Abs((long)exponent);
        double result = 1;
        while (power != 0)
        {
            if ((power & 1) != 0)
                result *= x;
            power >>= 1;
            if (power != 0)
                x *= x;
        }
        return exponent < 0 ? 1 / result : result;
    }
}
