// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the binary-to-decimal rounding in solidcore/src/threads/num.rs.

using System.Globalization;

namespace TedToolkit.Geometry;

internal static class ThreadNumberRounding
{
    private const int MaximumDecimalPlaces = 22;

    internal static double RoundHalfUp(double value, int decimalPlaces)
    {
        var exact = decimal.Parse(value.ToString("R", CultureInfo.InvariantCulture), NumberStyles.Float, CultureInfo.InvariantCulture);
        return (double)decimal.Round(exact, decimalPlaces, MidpointRounding.AwayFromZero);
    }

    internal static double RoundFourWithEpsilon(double value)
    {
        // The handbook scripts add this epsilon in the scaled rounding step.
        var integer = Math.Truncate(value * 10_000 + .5 + 1e-9);
        if (!double.IsFinite(integer))
            throw new ArithmeticException("The thread dimension could not be represented.");
        return integer == 0 ? 0 : integer / 10_000;
    }

    internal static decimal RoundDecimalToEven(double value, int binaryDecimalPlaces, int decimalPlaces)
    {
        if (!TryRoundToEven(value, binaryDecimalPlaces, out var rounded))
            throw new ArithmeticException("The thread dimension could not be represented.");
        var exact = decimal.Parse(rounded.ToString("R", CultureInfo.InvariantCulture), NumberStyles.Float, CultureInfo.InvariantCulture);
        return decimal.Round(exact, decimalPlaces);
    }

    internal static int MatchPositiveHundredths(double value)
    {
        if (!(value > 0 && value <= 1_000_000))
            return 0;
        var hundredths = (int)Math.Round(value * 100, MidpointRounding.AwayFromZero);
        return Math.Abs(hundredths / 100.0 - value) < 1e-9 ? hundredths : 0;
    }

    internal static bool TryRoundToEven(double value, int decimalPlaces, out double rounded)
    {
        rounded = 0;
        if (!double.IsFinite(value) || decimalPlaces is < 0 or > MaximumDecimalPlaces)
            return false;

        var bits = BitConverter.DoubleToUInt64Bits(value);
        var biasedExponent = (int)((bits >> 52) & 0x7ff);
        var exponent = Math.Max(1, biasedExponent) - 1075;
        if (exponent >= 0)
        {
            rounded = value;
            return true;
        }

        var shift = -exponent;
        if (shift >= 128)
        {
            rounded = double.CopySign(0, value);
            return true;
        }

        var significand = bits & ((1UL << 52) - 1);
        if (biasedExponent != 0)
            significand |= 1UL << 52;
        // A 53-bit significand times 10 raised to at most 22 fits in 127 bits.
        var scaled = (UInt128)significand;
        for (var place = 0; place < decimalPlaces; place++)
            scaled *= 10u;
        var integral = scaled >> shift;
        var remainder = scaled - (integral << shift);
        var midpoint = (UInt128)1 << (shift - 1);
        if (remainder > midpoint || (remainder == midpoint && (integral & 1u) != 0))
            integral++;

        var decimalText = string.Create(CultureInfo.InvariantCulture, $"{integral}e-{decimalPlaces}");
        rounded = double.CopySign(double.Parse(decimalText, CultureInfo.InvariantCulture), value);
        return true;
    }
}
