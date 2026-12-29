// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/det/atan2.rs and its limiting cases from libm's FreeBSD atan2.
// Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
//
// Developed at SunPro, a Sun Microsystems, Inc. business.
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.
//
// Developed at SunSoft, a Sun Microsystems, Inc. business.
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.

namespace TedToolkit.Geometry;

internal static class DeterministicAtan2
{
    private static readonly double[] Polynomial =
    [
        FromBits(0x3fd5_5555_5555_550d), FromBits(0xbfc9_9999_9998_ebc4),
        FromBits(0x3fc2_4924_9200_83ff), FromBits(0xbfbc_71c6_fe23_1671),
        FromBits(0x3fb7_45cd_c54c_206e), FromBits(0xbfb3_b0f2_af74_9a6d),
        FromBits(0x3fb1_0d66_a0d0_3d51), FromBits(0xbfad_de2d_52de_fd9a),
        FromBits(0x3fa9_7b4b_2476_0deb), FromBits(0xbfa2_b444_2c6a_6c2f),
        FromBits(0x3f90_ad3a_e322_da11),
    ];

    private static readonly (double High, double Low) AtanHalf =
        (FromBits(0x3fdd_ac67_0561_bb4f), FromBits(0x3c7a_2b7f_222f_65e2));
    private static readonly (double High, double Low) AtanOne =
        (FromBits(0x3fe9_21fb_5444_2d18), FromBits(0x3c81_a626_3314_5c07));
    private static readonly (double High, double Low) Pi =
        (FromBits(0x4009_21fb_5444_2d18), FromBits(0x3ca1_a626_3314_5c07));
    private static readonly (double High, double Low) HalfPi =
        (FromBits(0x3ff9_21fb_5444_2d18), FromBits(0x3c91_a626_3314_5c07));

    internal static double Evaluate(double y, double x)
    {
        var ax = Math.Abs(x);
        var ay = Math.Abs(y);
        if (!double.IsFinite(ax) || !double.IsFinite(ay) || ax == 0 || ay == 0)
            return Limit(y, x, ay, ax);

        var shallow = ay <= ax;
        var (small, big) = shallow ? (ay, ax) : (ax, ay);
        var exponent = Math.ILogB(big);
        if (exponent - Math.ILogB(small) > 60)
            return Limit(y, x, ay, ax);

        // The common power of two keeps the quotient residual within floating-point range.
        var scale = FromBits((ulong)(Math.Clamp(-exponent, -1022, 1023) + 1023) << 52);
        var (th, tl) = Divide(small * scale, 0, big * scale, 0);
        var angle = AtanUnit(th, tl);
        var (high, low) = (shallow, x > 0) switch
        {
            (true, true) => angle,
            (true, false) => Subtract(Pi, angle),
            (false, true) => Subtract(HalfPi, angle),
            _ => Add(HalfPi, angle),
        };
        var result = high + low;
        return y < 0 ? -result : result;
    }

    private static (double High, double Low) AtanUnit(double th, double tl)
    {
        if (th < 0.4375)
            return (th, AtanTail(th) + tl / (1 + th * th));

        // Reduce by 1/2 or 1, keeping the reduced quotient and sum in two parts.
        var half = th < 0.6875;
        var (ch, cl) = half ? AtanHalf : AtanOne;
        var (nh, nl) = half ? (2 * th - 1, 2 * tl) : (th - 1, tl);
        var (dh, dl) = TwoSum(half ? 2 : 1, th);
        var (uh, ul) = Divide(nh, nl, dh, dl + tl);
        var (sh, sl) = TwoSum(ch, uh);
        return (sh, sl + (cl + (AtanTail(uh) + ul / (1 + uh * uh))));
    }

    private static double AtanTail(double u)
    {
        var z = u * u;
        var w = z * z;
        var a = Polynomial;
        var even = z * (a[0] + w * (a[2] + w * (a[4] + w * (a[6] + w * (a[8] + w * a[10])))));
        var odd = w * (a[1] + w * (a[3] + w * (a[5] + w * (a[7] + w * a[9]))));
        return -(u * (even + odd));
    }

    private static (double High, double Low) TwoSum(double a, double b)
    {
        var sum = a + b;
        var bb = sum - a;
        return (sum, (a - (sum - bb)) + (b - bb));
    }

    private static (double High, double Low) Divide(double nh, double nl, double dh, double dl)
    {
        var high = nh / dh;
        var residual = Math.FusedMultiplyAdd(-high, dh, nh) + (nl - high * dl);
        return (high, residual / dh);
    }

    private static (double High, double Low) Add((double High, double Low) a, (double High, double Low) b)
    {
        var (sum, error) = TwoSum(a.High, b.High);
        return (sum, error + (a.Low + b.Low));
    }

    private static (double High, double Low) Subtract((double High, double Low) a, (double High, double Low) b) =>
        Add(a, (-b.High, -b.Low));

    private static double Limit(double y, double x, double ay, double ax)
    {
        if (double.IsNaN(x) || double.IsNaN(y))
            return x + y;

        var negativeX = double.IsNegative(x);
        if (ay == 0)
            return negativeX ? Math.CopySign(Pi.High, y) : y;
        if (ax == 0)
            return Math.CopySign(HalfPi.High, y);
        if (double.IsInfinity(ax))
        {
            var angle = double.IsInfinity(ay)
                ? (negativeX ? 3 * Pi.High / 4 : Pi.High / 4)
                : (negativeX ? Pi.High : 0);
            return Math.CopySign(angle, y);
        }

        var ix = BitConverter.DoubleToUInt64Bits(ax) >> 32;
        var iy = BitConverter.DoubleToUInt64Bits(ay) >> 32;
        if (double.IsInfinity(ay) || ix + (64UL << 20) < iy)
            return Math.CopySign(HalfPi.High, y);

        // In this branch the ratio rounds to its own atan or atan rounds to pi/2.
        // Keep libm's low-part subtraction for negative x between its 60- and 64-bit limits.
        var tinyNegativeQuadrant = negativeX && iy + (64UL << 20) < ix;
        var reduced = ay > ax ? HalfPi.High : tinyNegativeQuadrant ? 0 : Math.Abs(y / x);
        if (!negativeX)
            return Math.CopySign(reduced, y);
        return double.IsNegative(y) ? (reduced - Pi.Low) - Pi.High : Pi.High - (reduced - Pi.Low);
    }

    private static double FromBits(ulong bits) => BitConverter.UInt64BitsToDouble(bits);
}
