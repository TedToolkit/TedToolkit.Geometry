// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cubic Taylor model with an interval remainder used in fillet_section/feet_tm.rs.

using System.Runtime.CompilerServices;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal struct CubicTaylorModel
{
    [InlineArray(4)]
    private struct Coefficients { private Interval _first; }

    private Coefficients _coefficients;
    private Interval _remainder;

    internal static CubicTaylorModel Affine(Interval constant, Interval slope = default)
    {
        CubicTaylorModel result = default;
        result._coefficients[0] = constant;
        result._coefficients[1] = slope;
        return result;
    }

    private static Interval PowerRange(int order) => order == 0 ? (Interval)1 :
        (order & 1) == 0 ? new Interval(0, 1) : new Interval(-1, 1);

    private readonly Interval PolynomialRange()
    {
        Interval range = default;
        for (var i = 0; i < 4; i++)
            range += _coefficients[i] * PowerRange(i);
        return range;
    }

    internal readonly Interval Range() => PolynomialRange() + _remainder;

    internal readonly CubicTaylorModel Scale(Interval factor)
    {
        CubicTaylorModel result = default;
        for (var i = 0; i < 4; i++)
            result._coefficients[i] = _coefficients[i] * factor;
        result._remainder = _remainder * factor;
        return result;
    }

    public static CubicTaylorModel operator +(CubicTaylorModel a, CubicTaylorModel b)
    {
        for (var i = 0; i < 4; i++)
            a._coefficients[i] += b._coefficients[i];
        a._remainder += b._remainder;
        return a;
    }

    public static CubicTaylorModel operator -(CubicTaylorModel a, CubicTaylorModel b)
    {
        for (var i = 0; i < 4; i++)
            a._coefficients[i] = a._coefficients[i].TightSubtract(b._coefficients[i]);
        a._remainder = a._remainder.TightSubtract(b._remainder);
        return a;
    }

    public static CubicTaylorModel operator *(CubicTaylorModel a, CubicTaylorModel b)
    {
        Span<Interval> product = stackalloc Interval[7];
        product.Clear();
        for (var i = 0; i < 4; i++)
        for (var j = 0; j < 4; j++)
            product[i + j] += a._coefficients[i] * b._coefficients[j];
        CubicTaylorModel result = default;
        for (var i = 0; i < 4; i++)
            result._coefficients[i] = product[i];
        for (var i = 4; i <= 6; i++)
            result._remainder += product[i] * PowerRange(i);
        result._remainder += a._remainder * b.PolynomialRange() + b._remainder * a.PolynomialRange() +
            a._remainder * b._remainder;
        return result;
    }

    internal readonly bool TryPositiveReciprocal(out CubicTaylorModel inverse)
    {
        inverse = default;
        var range = Range();
        if (!range.IsFinite || range.Low <= 0)
            return false;
        Span<double> mid = stackalloc double[4];
        for (var i = 0; i < 4; i++)
            mid[i] = double.Lerp(_coefficients[i].Low, _coefficients[i].High, .5);
        if (!(mid[0] > 0 && double.IsFinite(mid[0])))
            mid[0] = double.Lerp(range.Low, range.High, .5);
        for (var n = 0; n < 4; n++)
        {
            var q = n == 0 ? 1d : 0d;
            for (var j = 1; j <= n; j++)
                q -= mid[j] * inverse._coefficients[n - j].Low;
            inverse._coefficients[n] = q / mid[0];
        }
        // For every t, 1/f - q = (1 - f*q) / f. All arithmetic forming this residual is enclosed.
        inverse._remainder = (Affine(1) - this * inverse).Range() / range;
        return inverse.Range().IsFinite;
    }
}
