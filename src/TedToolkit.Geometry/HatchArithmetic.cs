// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the dyadic phase and clipping bounds in SolidCore's hatch/phase.rs and hatch/clip.rs.

using System.Numerics;

namespace TedToolkit.Geometry;

internal readonly record struct HatchBound
{
    internal HatchBound(double low, double high, bool lowOpen = false, bool highOpen = false)
    {
        if (!(low <= high && double.IsFinite(low) && double.IsFinite(high)))
            throw new ArithmeticException("Hatch clipping requires finite ordered arithmetic enclosures.");
        Low = low;
        High = high;
        LowOpen = lowOpen;
        HighOpen = highOpen;
    }

    internal double Low { get; }
    internal double High { get; }
    private bool LowOpen { get; }
    private bool HighOpen { get; }
    internal double Middle => Low + (High - Low) * .5;

    internal int Sign => Low > 0 || Low == 0 && LowOpen ? 1 : High < 0 || High == 0 && HighOpen ? -1 :
        Low == 0 && High == 0 ? 0 : throw new ArithmeticException("Hatch contact cannot be classified within its enclosure.");

    internal static HatchBound At(double value) => new(value, value);
    internal static HatchBound Difference(double a, double b) => Sum(a, -b);

    private static HatchBound Sum(double a, double b)
    {
        var value = a + b;
        var part = value - a;
        var residual = (a - (value - part)) + (b - part);
        return FromResidual(value, residual);
    }

    internal static HatchBound Product(double a, double b)
    {
        var value = a * b;
        if (a == 0 || b == 0 || Math.Abs(a) == 1 || Math.Abs(b) == 1)
            return At(value);
        if (Quantum(a) + Quantum(b) < -1074)
            return new(Math.BitDecrement(value), Math.BitIncrement(value));
        return FromResidual(value, Math.FusedMultiplyAdd(a, b, -value));
    }

    internal static int Quantum(double value)
    {
        var field = (int)((BitConverter.DoubleToUInt64Bits(value) >> 52) & 0x7ff);
        return field == 0 ? -1074 : field - 1075;
    }

    private static HatchBound FromResidual(double value, double residual)
    {
        if (!double.IsFinite(value) || !double.IsFinite(residual))
            throw new ArithmeticException("Hatch clipping arithmetic exceeds the finite range.");
        return new(residual < 0 ? Math.BitDecrement(value) : value, residual > 0 ? Math.BitIncrement(value) : value);
    }

    public static HatchBound operator -(HatchBound value) => new(-value.High, -value.Low, value.HighOpen, value.LowOpen);

    public static HatchBound operator +(HatchBound a, HatchBound b) =>
        new(Sum(a.Low, b.Low).Low, Sum(a.High, b.High).High, a.LowOpen || b.LowOpen, a.HighOpen || b.HighOpen);

    public static HatchBound operator -(HatchBound a, HatchBound b) => a + -b;

    public static HatchBound operator *(HatchBound a, HatchBound b)
    {
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        var lowOpen = true;
        var highOpen = true;
        Accumulate(a.Low, a.LowOpen, b.Low, b.LowOpen);
        Accumulate(a.Low, a.LowOpen, b.High, b.HighOpen);
        Accumulate(a.High, a.HighOpen, b.Low, b.LowOpen);
        Accumulate(a.High, a.HighOpen, b.High, b.HighOpen);
        return new(low, high, lowOpen, highOpen);

        void Accumulate(double x, bool xOpen, double y, bool yOpen)
        {
            var product = Product(x, y);
            var open = xOpen && y != 0 || yOpen && x != 0;
            if (product.Low <= low)
            {
                lowOpen = product.Low < low ? open : lowOpen && open;
                low = product.Low;
            }
            if (product.High >= high)
            {
                highOpen = product.High > high ? open : highOpen && open;
                high = product.High;
            }
        }
    }

    public static HatchBound operator /(HatchBound a, HatchBound b)
    {
        if (b.Low <= 0 && b.High >= 0)
            throw new ArithmeticException("A clipping divisor cannot be proved nonzero.");
        var ll = Quotient(a.Low, b.Low);
        var lh = Quotient(a.Low, b.High);
        var hl = Quotient(a.High, b.Low);
        var hh = Quotient(a.High, b.High);
        return new(Math.Min(Math.Min(ll.Low, lh.Low), Math.Min(hl.Low, hh.Low)),
            Math.Max(Math.Max(ll.High, lh.High), Math.Max(hl.High, hh.High)));

        static HatchBound Quotient(double x, double y)
        {
            var q = x / y;
            return x == 0 || Math.Abs(y) == 1 || x == y || x == -y ? At(q) : new(Math.BitDecrement(q), Math.BitIncrement(q));
        }
    }

    internal HatchBound SquareRoot()
    {
        if (Low < 0)
            throw new ArithmeticException("A circle root cannot be proved real.");
        return new(RootEndpoint(Low, upper: false), RootEndpoint(High, upper: true));

        static double RootEndpoint(double value, bool upper)
        {
            var root = Math.Sqrt(value);
            for (var i = 0; i < 4; i++)
            {
                var squared = Product(root, root);
                if (upper ? squared.Low >= value : squared.High <= value)
                    return root;
                root = upper ? Math.BitIncrement(root) : Math.BitDecrement(root);
                if (!(root >= 0 && double.IsFinite(root)))
                    break;
            }
            throw new ArithmeticException("A circle root cannot be enclosed at the available precision.");
        }
    }
}

internal readonly record struct HatchParameter(HatchBound Bound, double Nearest);

internal readonly record struct HatchDyadic(BigInteger Coefficient, int Exponent)
{
    internal int Sign => Coefficient.Sign;

    internal static HatchDyadic FromDouble(double value)
    {
        if (!double.IsFinite(value))
            throw new ArithmeticException("Hatch phase requires finite inputs.");
        var bits = BitConverter.DoubleToUInt64Bits(value);
        var fraction = bits & ((1UL << 52) - 1);
        if (((bits >> 52) & 0x7ff) != 0)
            fraction |= 1UL << 52;
        return Normalize((bits >> 63) == 0 ? (BigInteger)fraction : -(BigInteger)fraction, HatchBound.Quantum(value));
    }

    public static HatchDyadic operator -(HatchDyadic value) => new(-value.Coefficient, value.Exponent);

    public static HatchDyadic operator +(HatchDyadic a, HatchDyadic b)
    {
        if (a.Sign == 0)
            return b;
        if (b.Sign == 0)
            return a;
        var exponent = Math.Min(a.Exponent, b.Exponent);
        return Normalize(a.AlignTo(exponent) + b.AlignTo(exponent), exponent);
    }

    public static HatchDyadic operator -(HatchDyadic a, HatchDyadic b) => a + -b;

    internal HatchDyadic Multiply(long index)
    {
        if (index == 0 || Sign == 0)
            return default;
        var factor = Normalize(index, 0);
        return Normalize(Coefficient * factor.Coefficient, Exponent + factor.Exponent);
    }

    internal BigInteger FloorRatio(HatchDyadic divisor)
    {
        if (Sign == 0)
            return BigInteger.Zero;
        var exponent = Math.Min(Exponent, divisor.Exponent);
        var quotient = BigInteger.DivRem(AlignTo(exponent), divisor.AlignTo(exponent), out var remainder);
        return remainder.Sign < 0 ? quotient - 1 : quotient;
    }

    internal HatchParameter ToParameter()
    {
        if (Sign == 0)
            return new(default, 0);
        var magnitude = BigInteger.Abs(Coefficient);
        var shift = Math.Max(0, (int)magnitude.GetBitLength() - 53);
        var truncated = magnitude >> shift;
        var low = Math.ScaleB((double)truncated, Exponent + shift);
        var remainder = magnitude - (truncated << shift);
        var high = remainder.IsZero ? low : Math.BitIncrement(low);
        var nearest = low;
        if (!remainder.IsZero)
        {
            var half = BigInteger.One << (shift - 1);
            if (remainder > half || remainder == half && !truncated.IsEven)
                nearest = high;
        }
        var open = low != high;
        return Sign < 0 ? new(new(-high, -low, open, open), -nearest) : new(new(low, high, open, open), nearest);
    }

    private BigInteger AlignTo(int exponent)
    {
        var shift = Exponent - exponent;
        if (shift + BigInteger.Abs(Coefficient).GetBitLength() > 127)
            throw new ArithmeticException("Hatch phase exceeds the exact arithmetic envelope.");
        return Coefficient << shift;
    }

    private static HatchDyadic Normalize(BigInteger coefficient, int exponent)
    {
        if (exponent is < -1074 or > 1023 || BigInteger.Abs(coefficient).GetBitLength() > 127)
            throw new ArithmeticException("Hatch phase exceeds the exact arithmetic envelope.");
        if (coefficient.IsZero)
            return default;
        var shift = (int)BigInteger.TrailingZeroCount(coefficient);
        if (exponent + shift > 1023)
            throw new ArithmeticException("Hatch phase exceeds the exact arithmetic envelope.");
        return new(coefficient >> shift, exponent + shift);
    }
}
