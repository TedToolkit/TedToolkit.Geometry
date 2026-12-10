// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact designation parsing in solidcore/src/threads/custom.rs.

using System.Diagnostics.CodeAnalysis;
using System.Globalization;
using System.Text;

namespace TedToolkit.Geometry;

public sealed partial class CustomThread
{
    private const string Word = "Custom";
    private const int MaximumDesignationBytes = 64;
    private const int FractionDigits = 6;
    private const string Precision = "a custom thread's numbers have at most six decimals";
    private const string DesignationForms =
        "a custom thread is written Custom <d>x<P>x<angle> for a V (Custom 10x1.5x60) or Custom <symbol><d>x<P> for another profile, "
        + "its symbol Tr, Acme, S, Butt or Square (Custom Tr20x2.5)";
    private const string MissingDesignation = "custom thread of that designation (Custom <d>x<P>x<angle> or Custom <symbol><d>x<P>)";
    private const string UnknownProfile = "custom thread profile symbol (Tr, Acme, S, Butt or Square; a V is written by its angle)";

    /// <summary>Parses an invariant custom thread designation, accepting a decimal point or comma and either spelling of the multiplication sign.</summary>
    /// <remarks>A V uses <c>Custom 10x1.5x60</c>. Other forms place the profile symbol before the size, as in <c>Custom Tr20x2.5</c>.</remarks>
    public static bool TryParse(string? designation, [NotNullWhen(true)] out CustomThread? thread, out CustomThreadRefusal refusal) =>
        TryParse(designation, out thread, out refusal, out _);

    internal static bool TryParse(string? designation, [NotNullWhen(true)] out CustomThread? thread, out CustomThreadRefusal refusal,
        out bool hasCustomPrefix)
    {
        thread = null;
        hasCustomPrefix = false;
        refusal = new(CustomThreadRefusalKind.NotFound, Detail: MissingDesignation);
        if (designation is null || IsTooLong(designation))
            return false;
        var text = designation.AsSpan().TrimStart();
        if (text.Length < Word.Length || !Ascii.IsValid(text[..Word.Length]) || !text.StartsWith(Word, StringComparison.OrdinalIgnoreCase))
            return false;
        hasCustomPrefix = true;

        var rest = text[Word.Length..].TrimStart();
        var endOfSymbol = ReadLetterCount(rest);
        var symbol = rest[..endOfSymbol];
        var numbers = rest[endOfSymbol..].ToString().Split(['x', 'X', '×'], StringSplitOptions.TrimEntries);

        CustomThreadProfile profile;
        if (symbol.IsEmpty && numbers.Length == 3)
        {
            if (!TryReadAngle(numbers[2], out profile, out refusal))
                return false;
        }
        else if (!symbol.IsEmpty && numbers.Length == 2 && !symbol.Equals("v", StringComparison.OrdinalIgnoreCase))
        {
            if (!TryReadSymbol(symbol, out profile, out refusal))
                return false;
        }
        else
        {
            refusal = Invalid(DesignationForms);
            return false;
        }

        return TryReadLength(numbers[0], DiameterParameter, MaximumDiameter, "the diameter of a custom thread is not a decimal number",
                out var diameter, out refusal)
            && TryReadLength(numbers[1], PitchParameter, ToMillimetres(diameter), "the pitch of a custom thread is not a decimal number",
                out var pitch, out refusal)
            && TryCreateQuantized(profile, diameter, pitch, out thread, out refusal);
    }

    /// <summary>Parses a profile token such as <c>V47.5</c>, <c>Acme</c> or <c>Butt</c>.</summary>
    public static bool TryParseProfile(string? token, out CustomThreadProfile profile, out CustomThreadRefusal refusal)
    {
        profile = default;
        refusal = new(CustomThreadRefusalKind.NotFound, Detail: UnknownProfile);
        if (token is null || IsTooLong(token))
            return false;

        var text = token.AsSpan().Trim();
        var endOfSymbol = ReadLetterCount(text);
        var symbol = text[..endOfSymbol];
        var rest = text[endOfSymbol..].Trim();
        if (symbol.Equals("v", StringComparison.OrdinalIgnoreCase))
            return TryReadAngle(rest, out profile, out refusal);
        return rest.IsEmpty && TryReadSymbol(symbol, out profile, out refusal);
    }

    private static bool TryReadSymbol(ReadOnlySpan<char> symbol, out CustomThreadProfile profile, out CustomThreadRefusal refusal)
    {
        var form = symbol.ToString().ToUpperInvariant() switch
        {
            "TR" => CustomThreadForm.Trapezoidal,
            "ACME" => CustomThreadForm.Acme,
            "S" => CustomThreadForm.MetricButtress,
            "BUTT" => CustomThreadForm.InchButtress,
            "SQUARE" => CustomThreadForm.Square,
            _ => (CustomThreadForm?)null,
        };
        profile = form is { } value ? new(value) : default;
        refusal = form.HasValue ? default : new(CustomThreadRefusalKind.NotFound, Detail: UnknownProfile);
        return form.HasValue;
    }

    private static bool TryReadAngle(ReadOnlySpan<char> text, out CustomThreadProfile profile, out CustomThreadRefusal refusal)
    {
        profile = default;
        var kind = ReadNumber(text, out var angle);
        if (kind == NumberKind.Millionths && angle is >= 20_000_000 and <= 90_000_000)
        {
            profile = new(CustomThreadForm.V, ToMillimetres(angle));
            refusal = default;
            return true;
        }
        refusal = Invalid(kind switch
        {
            NumberKind.TooFine => Precision,
            NumberKind.Malformed => "a custom V thread's included angle, the number after its pitch, is not a number of degrees",
            _ => AngleRange,
        });
        return false;
    }

    private static bool TryReadLength(string text, string parameter, double maximum, string malformed,
        out ulong length, out CustomThreadRefusal refusal)
    {
        var kind = ReadNumber(text, out length);
        refusal = default;
        switch (kind)
        {
            case NumberKind.Millionths:
                return true;
            case NumberKind.Beyond:
                var number = double.Parse(text.Replace(',', '.'), NumberStyles.AllowLeadingSign | NumberStyles.AllowDecimalPoint,
                    CultureInfo.InvariantCulture);
                if (CheckLength(parameter, number, maximum, out refusal))
                    refusal = new(CustomThreadRefusalKind.Arithmetic, parameter);
                return false;
            default:
                refusal = Invalid(kind == NumberKind.TooFine ? Precision : malformed);
                return false;
        }
    }

    private static NumberKind ReadNumber(ReadOnlySpan<char> text, out ulong number)
    {
        number = 0;
        var negative = !text.IsEmpty && text[0] == '-';
        var unsigned = !text.IsEmpty && text[0] is '-' or '+' ? text[1..] : text;
        var separator = unsigned.IndexOfAny('.', ',');
        var whole = separator < 0 ? unsigned : unsigned[..separator];
        var fraction = separator < 0 ? default : unsigned[(separator + 1)..];
        if ((whole.IsEmpty && fraction.IsEmpty) || whole.ContainsAnyExceptInRange('0', '9') || fraction.ContainsAnyExceptInRange('0', '9'))
            return NumberKind.Malformed;
        if (negative)
            return NumberKind.Beyond;
        fraction = fraction.TrimEnd('0');
        if (fraction.Length > FractionDigits)
            return NumberKind.TooFine;

        var integer = 0UL;
        if (!whole.IsEmpty && !ulong.TryParse(whole, NumberStyles.None, CultureInfo.InvariantCulture, out integer))
            return NumberKind.Beyond;
        var remainder = 0UL;
        foreach (var digit in fraction)
            remainder = remainder * 10 + (ulong)(digit - '0');
        for (var decimals = fraction.Length; decimals < FractionDigits; decimals++)
            remainder *= 10;
        if (integer > (ulong.MaxValue - remainder) / UnitsPerMillimetre)
            return NumberKind.Beyond;
        number = integer * UnitsPerMillimetre + remainder;
        return number == 0 ? NumberKind.Beyond : NumberKind.Millionths;
    }

    private static bool IsTooLong(string text) => text.Length > MaximumDesignationBytes || Encoding.UTF8.GetByteCount(text) > MaximumDesignationBytes;

    private static int ReadLetterCount(ReadOnlySpan<char> text)
    {
        var i = 0;
        while (i < text.Length && char.IsAsciiLetter(text[i]))
            i++;
        return i;
    }

    private static string Symbol(CustomThreadForm form) => form switch
    {
        CustomThreadForm.Trapezoidal => "Tr",
        CustomThreadForm.Acme => "Acme",
        CustomThreadForm.MetricButtress => "S",
        CustomThreadForm.InchButtress => "Butt",
        CustomThreadForm.Square => "Square",
        _ => throw new ArgumentOutOfRangeException(nameof(form)),
    };

    private enum NumberKind
    {
        Millionths,
        Beyond,
        TooFine,
        Malformed,
    }
}
