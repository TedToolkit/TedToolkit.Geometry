// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the preferred number computations in solidcore/src/threads/num.rs.

using System.Globalization;

namespace TedToolkit.Geometry;

internal static class ThreadToleranceR40
{
    private static ReadOnlySpan<ushort> Digits =>
        [100, 106, 112, 118, 125, 132, 140, 150, 160, 170, 180, 190, 200, 212, 224, 236, 250, 265, 280, 300,
            315, 335, 355, 375, 400, 425, 450, 475, 500, 530, 560, 600, 630, 670, 710, 750, 800, 850, 900, 950];

    internal static double? GetPrintedNumber(int step) => GetNumber(step, printed: true);

    internal static double? GetExactNumber(int step) => GetNumber(step, printed: false);

    internal static int? GetNearestStep(double value, bool tiesGoUp)
    {
        if (!(value > 0 && double.IsNormal(value)))
            return null;
        var decade = GetDecimalExponent(value);
        if (decade is < -307 or > 307)
            return null;

        var startingStep = decade * Digits.Length;
        var lower = startingStep;
        for (var step = startingStep + 1; step < startingStep + Digits.Length; step++)
        {
            if (GetNumber(step, printed: false) > value)
                break;
            lower = step;
        }
        var upper = lower + 1;
        var lowNumber = GetNumber(lower, printed: false)!.Value;
        var highNumber = GetNumber(upper, printed: false)!.Value;
        // Normalizing with one power of two keeps the product finite without moving a rounding boundary.
        var scale = Math.ScaleB(1, Math.Max(-Math.ILogB(value), -1022));
        var scaled = value * scale;
        var product = (lowNumber * scale) * (highNumber * scale);
        var goesUp = tiesGoUp ? scaled >= Math.Sqrt(product) : scaled * scaled > product;
        return goesUp ? upper : lower;
    }

    private static double? GetNumber(int step, bool printed)
    {
        var decade = Math.DivRem(step, Digits.Length, out var index);
        if (index < 0)
        {
            index += Digits.Length;
            decade--;
        }
        var digits = Digits[index];
        var displayed = printed && decade < 2 ? GetTwoDigitForm(digits) : digits;
        var text = string.Create(CultureInfo.InvariantCulture, $"{displayed}e{decade - 2}");
        var value = double.Parse(text, CultureInfo.InvariantCulture);
        return double.IsNormal(value) && value > 0 ? value : null;
    }

    private static int GetTwoDigitForm(int value) => value switch
    {
        106 => 105, 112 => 110, 118 => 120, 132 => 130, 212 => 210, 224 => 220, 236 => 240,
        265 => 260, 315 => 320, 335 => 340, 355 => 360, 375 => 380, 425 => 420, 475 => 480,
        _ => value,
    };

    private static int GetDecimalExponent(double value)
    {
        var text = value.ToString("R", CultureInfo.InvariantCulture).AsSpan();
        var exponentMarker = text.IndexOf('E');
        if (exponentMarker >= 0)
            return int.Parse(text[(exponentMarker + 1)..], CultureInfo.InvariantCulture);
        var point = text.IndexOf('.');
        if (point < 0)
            return text.Length - 1;
        if (text[0] != '0')
            return point - 1;
        var firstNonzero = text[(point + 1)..].IndexOfAnyExcept('0');
        return -firstNonzero - 1;
    }
}
