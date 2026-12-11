// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_executive/session/planar_bands/interval.rs.

namespace TedToolkit.Geometry;

public static partial class PlanarBandClearance
{
    // Nonoverlapping, finite components in order of increasing significance.
    private readonly struct Scalar
    {
        private readonly double[]? _terms;
        private ReadOnlySpan<double> Terms => _terms;
        internal int Sign => FloatingPointExpansion.Sign(Terms);

        private Scalar(double[] terms)
        {
            if (Array.Exists(terms, static x => !double.IsFinite(x)))
                throw RangeError();
            _terms = Array.FindAll(terms, static x => x != 0);
        }

        public static implicit operator Scalar(double value) => value == 0 ? default : new([value]);
        public static Scalar operator +(Scalar a, Scalar b) => new(FloatingPointExpansion.Add(a.Terms, b.Terms));
        public static Scalar operator -(Scalar a, Scalar b) => new(FloatingPointExpansion.Subtract(a.Terms, b.Terms));
        public static Scalar operator -(Scalar a) => default(Scalar) - a;

        public static Scalar operator *(Scalar a, Scalar b)
        {
            Scalar product = default;
            foreach (var factor in b.Terms)
            {
                if (!FloatingPointExpansion.TryScale(a.Terms, factor, out var terms))
                    throw RangeError();
                product += new Scalar(terms);
            }
            return product;
        }
    }

    private static ArithmeticException RangeError() => new("Retained band interval outside exact arithmetic range.");

    private readonly record struct Quadratic(Scalar Constant, Scalar Linear, Scalar Squared);

    // (A + B sqrt(D)) / Q, with D >= 0 and Q > 0.
    private readonly record struct Root(Scalar A, Scalar B, Scalar D, Scalar Q)
    {
        internal static Root Rational(double value) => new(value, 0, 0, 1);

        internal int Compare(Root other)
        {
            var a = A * other.Q - other.A * Q;
            var b = B * other.Q;
            var c = -(other.B * Q);
            var left = RadicalSign(a, b, D);
            if (c.Sign == 0 || other.D.Sign == 0)
                return left;
            if (left == 0 || left == c.Sign)
                return c.Sign;
            return left * RadicalSign(a * a + b * b * D - c * c * other.D, (a * b) * 2, D);
        }

        private static int RadicalSign(Scalar a, Scalar b, Scalar d)
        {
            if (b.Sign == 0 || d.Sign == 0)
                return a.Sign;
            if (a.Sign == 0 || a.Sign == b.Sign)
                return b.Sign;
            return a.Sign * (a * a - b * b * d).Sign;
        }

        internal double Floor()
        {
            var low = 0d;
            var high = 1d;
            if (Compare(Rational(high)) == 0) return high;
            if (Compare(Rational(low)) == 0) return low;
            for (var i = 0; i < 1075; i++)
            {
                var mid = low + (high - low) * .5;
                if (mid == low || mid == high) return low;
                var sign = Compare(Rational(mid));
                if (sign == 0) return mid;
                if (sign > 0) low = mid;
                else high = mid;
            }
            throw RangeError();
        }
    }

    private readonly record struct OpenInterval(Root Low, Root High)
    {
        internal double? Interior()
        {
            var low = Math.BitIncrement(Low.Floor());
            var high = High.Floor();
            if (High.Compare(Root.Rational(high)) == 0)
                high = Math.BitDecrement(high);
            return low <= high ? Math.Clamp(low + (high - low) * .5, low, high) : null;
        }
    }

    private static double? RetainedParameter(List<Quadratic> bounds)
    {
        var zero = Root.Rational(0);
        var one = Root.Rational(1);
        var kept = new List<OpenInterval> { new(zero, one) };
        foreach (var (c, b, a) in bounds)
        {
            OpenInterval blocked;
            if (a.Sign == 0)
            {
                if (b.Sign == 0)
                {
                    if (c.Sign <= 0) return null;
                    continue;
                }
                blocked = b.Sign > 0 ? new(zero, new(-c, 0, 0, b)) : new(new(c, 0, 0, -b), one);
            }
            else
            {
                var discriminant = b * b - (a * c) * 4;
                if (discriminant.Sign < 0) continue;
                blocked = new(new(-b, -1, discriminant, 2 * a), new(-b, 1, discriminant, 2 * a));
            }

            var remaining = new List<OpenInterval>();
            foreach (var interval in kept)
            {
                if (blocked.Low.Compare(interval.High) >= 0 || blocked.High.Compare(interval.Low) <= 0)
                    remaining.Add(interval);
                else
                {
                    if (interval.Low.Compare(blocked.Low) < 0)
                        remaining.Add(new(interval.Low, blocked.Low));
                    if (blocked.High.Compare(interval.High) < 0)
                        remaining.Add(new(blocked.High, interval.High));
                }
            }
            kept = remaining;
            if (kept.Count == 0) return null;
        }
        var half = Root.Rational(.5);
        if (kept.Exists(component => component.Low.Compare(half) < 0 && component.High.Compare(half) > 0))
            return .5;
        foreach (var component in kept)
            if (component.Interior() is { } parameter) return parameter;
        throw new ArithmeticException("Retained band interval has no representable interior parameter.");
    }
}
