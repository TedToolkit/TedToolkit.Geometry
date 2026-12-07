// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact nominal dimensions in solidcore/src/threads/unified.rs and threads/num.rs.

using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A nominal inch-thread diameter stored in exact ten-thousandths of an inch.</summary>
/// <param name="TenThousandths">The diameter in units of 0.0001 inch.</param>
public readonly record struct UnifiedThreadNominalSize(uint TenThousandths)
{
    internal const uint UnitsPerSixteenth = 625;
    internal const uint UnitsPerInch = 10_000;

    /// <summary>The nominal major diameter in inches.</summary>
    public double Inches => TenThousandths / (double)UnitsPerInch;

    /// <summary>The gauge number for a numbered size from #0 to #12, if applicable.</summary>
    public int? Number => TenThousandths is >= 600 and <= 2160 && (TenThousandths - 600) % 130 == 0
        ? (int)((TenThousandths - 600) / 130)
        : null;

    /// <summary>Gets the nominal diameter of a gauge size from #0 to #12.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The gauge number is outside the supported range.</exception>
    public static UnifiedThreadNominalSize FromNumber(int number) =>
        number is >= 0 and <= 12
            ? new(GetNumberUnits((uint)number))
            : throw new ArgumentOutOfRangeException(nameof(number), number, "A gauge number must be from 0 to 12.");

    /// <summary>Gets a diameter from a whole number of sixteenths of an inch.</summary>
    /// <exception cref="OverflowException">The converted size exceeds <see cref="uint.MaxValue"/> ten-thousandths of an inch.</exception>
    public static UnifiedThreadNominalSize FromSixteenths(uint sixteenths) => new(checked(sixteenths * UnitsPerSixteenth));

    /// <summary>Parses a gauge size, mixed fraction, whole inch, or decimal inch value in invariant notation.</summary>
    public static bool TryParse(string? text, out UnifiedThreadNominalSize size)
    {
        size = default;
        var value = text.AsSpan().Trim();
        if (value.IsEmpty)
            return false;

        if (value[0] == '#')
        {
            if (!TryReadUnsigned(value[1..], out var number) || number > 12)
                return false;
            size = new(GetNumberUnits(number));
            return true;
        }

        if (value.Contains('/'))
            return TryParseFraction(value, out size);

        if (value[0] == '+')
            value = value[1..];
        var point = value.IndexOf('.');
        var whole = point < 0 ? value : value[..point];
        var fraction = point < 0 ? default : value[(point + 1)..];
        if ((whole.IsEmpty && fraction.IsEmpty) || fraction.Length > 36)
            return false;

        uint inches = 0;
        if (!whole.IsEmpty && (whole[0] == '+' || !TryReadUnsigned(whole, out inches)))
            return false;

        UInt128 coefficient = inches;
        foreach (var character in fraction)
        {
            var digit = character - '0';
            if (digit is < 0 or > 9 || coefficient > ((UInt128)Int128.MaxValue - (uint)digit) / 10)
                return false;
            coefficient = coefficient * 10 + (uint)digit;
        }
        for (var i = fraction.Length; i < 4; i++)
            coefficient *= 10;
        for (var i = 4; i < fraction.Length; i++)
        {
            if (coefficient % 10 != 0)
                return false;
            coefficient /= 10;
        }

        if (coefficient == 0 || coefficient > uint.MaxValue)
            return false;
        size = new((uint)coefficient);
        return true;
    }

    /// <summary>Formats the size in gauge, fractional, whole-inch or decimal notation.</summary>
    /// <param name="hyphenated">Whether to place a hyphen between the whole inches and fraction.</param>
    public string Format(bool hyphenated = false)
    {
        if (Number is int number)
            return FormattableString.Invariant($"#{number}");

        var (whole, rest) = uint.DivRem(TenThousandths, UnitsPerInch);
        if (rest == 0)
            return whole.ToString(CultureInfo.InvariantCulture);
        if (rest % UnitsPerSixteenth != 0)
        {
            return rest % 10 == 0
                ? FormattableString.Invariant($"{whole}.{rest / 10:D3}")
                : FormattableString.Invariant($"{whole}.{rest:D4}");
        }

        var numerator = rest / UnitsPerSixteenth;
        uint denominator = 16;
        while (numerator % 2 == 0)
        {
            numerator /= 2;
            denominator /= 2;
        }
        var fraction = FormattableString.Invariant($"{numerator}/{denominator}");
        return whole == 0 ? fraction : FormattableString.Invariant($"{whole}{(hyphenated ? "-" : " ")}{fraction}");
    }

    /// <summary>Formats the size with a space between any whole inches and fraction.</summary>
    public override string ToString() => Format();

    internal static uint GetNumberUnits(uint number) => 600 + 130 * number;

    private static bool TryParseFraction(ReadOnlySpan<char> value, out UnifiedThreadNominalSize size)
    {
        size = default;
        var separator = value.LastIndexOfAny(' ', '-');
        uint whole = 0;
        if (separator >= 0 && !TryReadUnsigned(value[..separator], out whole))
            return false;
        var fraction = value[(separator + 1)..];
        var slash = fraction.IndexOf('/');
        if (slash < 0 || !TryReadUnsigned(fraction[..slash], out var numerator) ||
            !TryReadUnsigned(fraction[(slash + 1)..], out var denominator) ||
            denominator == 0 || numerator >= denominator || 16 % denominator != 0)
            return false;

        var units = ((ulong)whole * 16 + numerator * (16 / denominator)) * UnitsPerSixteenth;
        if (units > uint.MaxValue)
            return false;
        size = new((uint)units);
        return true;
    }

    private static bool TryReadUnsigned(ReadOnlySpan<char> text, out uint result) =>
        uint.TryParse(text, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out result) &&
        !text.IsEmpty && text[0] != '-' && !text.Contains('\0');
}

/// <summary>A number of threads per inch stored in exact half threads per inch.</summary>
/// <param name="Halves">Twice the number of threads per inch.</param>
public readonly record struct UnifiedThreadTpi(uint Halves)
{
    /// <summary>The number of threads per inch.</summary>
    public double Value => Halves / 2.0;

    /// <summary>Creates a pitch from a whole number of threads per inch.</summary>
    public static UnifiedThreadTpi FromWhole(ushort threadsPerInch) => new(2U * threadsPerInch);

    /// <summary>Formats a whole value or a value ending in a half.</summary>
    /// <param name="hyphenated">Whether to place a hyphen between the whole value and its half.</param>
    public string Format(bool hyphenated = false)
    {
        var whole = (Halves / 2).ToString(CultureInfo.InvariantCulture);
        return Halves % 2 == 0 ? whole : whole + (hyphenated ? "-1/2" : " 1/2");
    }

    /// <summary>Formats the number of threads per inch, using a space before a fractional half.</summary>
    public override string ToString() => Format();
}
