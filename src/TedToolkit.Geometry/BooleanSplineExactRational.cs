// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded exact arithmetic in surface/bspline_coincide/exact_rat.rs.

using System.Numerics;

namespace TedToolkit.Geometry;

// Every accepted operation is exact. Excessive integer size declines the caller's proof;
// it never replaces an exact rational with its floating-point approximation.
internal readonly struct BooleanSplineExactRational : IEquatable<BooleanSplineExactRational>, IComparable<BooleanSplineExactRational>
{
    private const int MaximumBits = 16_384;
    private readonly BigInteger _numerator;
    private readonly BigInteger _denominator;

    private BigInteger Denominator => _denominator.IsZero ? BigInteger.One : _denominator;
    internal bool IsZero => _numerator.IsZero;
    internal static BooleanSplineExactRational One => new(BigInteger.One, BigInteger.One);

    private BooleanSplineExactRational(BigInteger numerator, BigInteger denominator)
    {
        if (denominator.IsZero)
            throw new ArithmeticException("An exact spline parameter denominator is zero.");
        if (numerator.IsZero)
        {
            _numerator = default;
            _denominator = default;
            return;
        }
        if (denominator.Sign < 0)
        {
            numerator = -numerator;
            denominator = -denominator;
        }
        var common = BigInteger.GreatestCommonDivisor(numerator, denominator);
        _numerator = numerator / common;
        _denominator = denominator / common;
        CheckSize(_numerator);
        CheckSize(_denominator);
    }

    internal static BooleanSplineExactRational FromDouble(double value)
    {
        if (!double.IsFinite(value))
            throw new ArithmeticException("An exact spline coefficient must be finite.");
        var bits = BitConverter.DoubleToUInt64Bits(value);
        var exponent = (int)((bits >> 52) & 0x7ff);
        var fraction = bits & 0x000f_ffff_ffff_ffffUL;
        var magnitude = exponent == 0 ? fraction : fraction | (1UL << 52);
        if (magnitude == 0)
            return default;
        var power = exponent == 0 ? -1074 : exponent - 1075;
        BigInteger numerator = magnitude;
        if ((bits >> 63) != 0)
            numerator = -numerator;
        return power >= 0 ? new(numerator << power, BigInteger.One) : new(numerator, BigInteger.One << -power);
    }

    internal static BooleanSplineExactRational FromInteger(BigInteger value) => new(value, BigInteger.One);

    public static BooleanSplineExactRational operator +(BooleanSplineExactRational a, BooleanSplineExactRational b)
    {
        if (a.IsZero || b.IsZero)
            return a.IsZero ? b : a;
        var da = a.Denominator;
        var db = b.Denominator;
        var common = BigInteger.GreatestCommonDivisor(da, db);
        var left = db / common;
        var right = da / common;
        return new(Product(a._numerator, left) + Product(b._numerator, right), Product(da, left));
    }

    public static BooleanSplineExactRational operator -(BooleanSplineExactRational a, BooleanSplineExactRational b) =>
        a + new BooleanSplineExactRational(-b._numerator, b.Denominator);

    public static BooleanSplineExactRational operator *(BooleanSplineExactRational a, BooleanSplineExactRational b)
    {
        if (a.IsZero || b.IsZero)
            return default;
        var an = a._numerator;
        var bn = b._numerator;
        var ad = a.Denominator;
        var bd = b.Denominator;
        var left = BigInteger.GreatestCommonDivisor(an, bd);
        var right = BigInteger.GreatestCommonDivisor(bn, ad);
        return new(Product(an / left, bn / right), Product(ad / right, bd / left));
    }

    public static BooleanSplineExactRational operator /(BooleanSplineExactRational a, BooleanSplineExactRational b) =>
        a * new BooleanSplineExactRational(b.Denominator, b._numerator);

    public int CompareTo(BooleanSplineExactRational other)
    {
        if (_numerator.Sign != other._numerator.Sign)
            return _numerator.Sign.CompareTo(other._numerator.Sign);
        var common = BigInteger.GreatestCommonDivisor(Denominator, other.Denominator);
        return Product(_numerator, other.Denominator / common)
            .CompareTo(Product(other._numerator, Denominator / common));
    }

    public bool Equals(BooleanSplineExactRational other) => _numerator == other._numerator && _denominator == other._denominator;
    public override bool Equals(object? obj) => obj is BooleanSplineExactRational other && Equals(other);
    public override int GetHashCode() => HashCode.Combine(_numerator, _denominator);
    public static bool operator ==(BooleanSplineExactRational a, BooleanSplineExactRational b) => a.Equals(b);
    public static bool operator !=(BooleanSplineExactRational a, BooleanSplineExactRational b) => !a.Equals(b);
    public static bool operator <(BooleanSplineExactRational a, BooleanSplineExactRational b) => a.CompareTo(b) < 0;
    public static bool operator >(BooleanSplineExactRational a, BooleanSplineExactRational b) => a.CompareTo(b) > 0;
    public static bool operator <=(BooleanSplineExactRational a, BooleanSplineExactRational b) => a.CompareTo(b) <= 0;
    public static bool operator >=(BooleanSplineExactRational a, BooleanSplineExactRational b) => a.CompareTo(b) >= 0;

    private static BigInteger Product(BigInteger a, BigInteger b)
    {
        if (a.IsZero || b.IsZero)
            return default;
        if (BigInteger.Abs(a).GetBitLength() + BigInteger.Abs(b).GetBitLength() > MaximumBits + 1)
            throw new ArithmeticException("The exact spline coefficient exceeds the rational work limit.");
        var product = a * b;
        CheckSize(product);
        return product;
    }

    private static void CheckSize(BigInteger value)
    {
        if (BigInteger.Abs(value).GetBitLength() > MaximumBits)
            throw new ArithmeticException("The exact spline coefficient exceeds the rational work limit.");
    }
}
