// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact rational arithmetic in solidcore/src/threads/num/ratio.rs.

using System.Globalization;

namespace TedToolkit.Geometry;

internal readonly struct ThreadFraction
{
    private readonly Int128 _numerator;
    private readonly Int128 _denominator;

    internal ThreadFraction(Int128 numerator, Int128 denominator)
    {
        if (denominator == 0)
            throw new DivideByZeroException();
        var divisor = GreatestCommonDivisor(numerator, denominator);
        var signedDivisor = denominator > 0 ? divisor : -divisor;
        _numerator = checked(numerator / signedDivisor);
        _denominator = checked(denominator / signedDivisor);
    }

    internal bool IsPositive => _numerator > 0;

    internal static ThreadFraction FromPositiveDouble(double value)
    {
        var text = value.ToString("R", CultureInfo.InvariantCulture);
        var exponentIndex = text.IndexOf('E');
        var significand = exponentIndex < 0 ? text : text[..exponentIndex];
        var exponent = exponentIndex < 0 ? 0 : int.Parse(text.AsSpan(exponentIndex + 1), CultureInfo.InvariantCulture);
        var point = significand.IndexOf('.');
        var digits = point < 0 ? significand : significand.Remove(point, 1);
        var scale = (point < 0 ? 0 : significand.Length - point - 1) - exponent;
        var fixedDigits = scale >= 0 ? Math.Max(digits.Length, scale + 1) : digits.Length - scale;
        if (fixedDigits > 30)
            throw new ArithmeticException("The dimension exceeds the supported exact decimal precision.");
        var numerator = Int128.Parse(digits, NumberStyles.None, CultureInfo.InvariantCulture);
        return scale < 0 ? new(checked(numerator * PowerOfTen(-scale)), 1) : new(numerator, PowerOfTen(scale));
    }

    internal ThreadFraction Round(int places, bool tiesAwayFromZero = false)
    {
        var scale = PowerOfTen(places);
        var scaled = this * new ThreadFraction(scale, 1);
        var (integer, remainder) = Int128.DivRem(scaled._numerator, scaled._denominator);
        var doubled = checked(2 * Int128.Abs(remainder));
        if (doubled > scaled._denominator || (doubled == scaled._denominator && (tiesAwayFromZero || integer % 2 != 0)))
            integer = checked(integer + Int128.Sign(remainder));
        return new(integer, scale);
    }

    internal double ToDouble() => (double)_numerator / (double)_denominator;

    internal double ToCheckedDouble()
    {
        const long limit = 1L << 53;
        if (_numerator < -limit || _numerator > limit || _denominator > limit)
            throw new ArithmeticException("The reference dimension cannot be converted from exactly represented integers.");
        return ToDouble();
    }

    public static ThreadFraction operator +(ThreadFraction left, ThreadFraction right)
    {
        var divisor = GreatestCommonDivisor(left._denominator, right._denominator);
        var leftFactor = right._denominator / divisor;
        var rightFactor = left._denominator / divisor;
        return new(checked(left._numerator * leftFactor + right._numerator * rightFactor), checked(rightFactor * right._denominator));
    }

    public static ThreadFraction operator -(ThreadFraction left, ThreadFraction right) =>
        left + new ThreadFraction(checked(-right._numerator), right._denominator);

    public static ThreadFraction operator *(ThreadFraction left, ThreadFraction right)
    {
        var leftDivisor = GreatestCommonDivisor(left._numerator, right._denominator);
        var rightDivisor = GreatestCommonDivisor(right._numerator, left._denominator);
        return new(checked(left._numerator / leftDivisor * (right._numerator / rightDivisor)),
            checked(left._denominator / rightDivisor * (right._denominator / leftDivisor)));
    }

    public static ThreadFraction operator /(ThreadFraction left, ThreadFraction right) => left * new ThreadFraction(right._denominator, right._numerator);

    private static Int128 PowerOfTen(int exponent)
    {
        Int128 number = 1;
        for (var i = 0; i < exponent; i++)
            number = checked(number * 10);
        return number;
    }

    private static Int128 GreatestCommonDivisor(Int128 a, Int128 b)
    {
        a = Int128.Abs(a);
        b = Int128.Abs(b);
        while (b != 0)
            (a, b) = (b, a % b);
        return a;
    }
}
