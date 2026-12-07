// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the BSW, BSF and BA size selection in solidcore/src/threads/whitworth.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>The three related British thread series.</summary>
public enum WhitworthThreadSeries
{
    /// <summary>British Standard Whitworth, a coarse inch series.</summary>
    Bsw,
    /// <summary>British Standard Fine, an inch series.</summary>
    Bsf,
    /// <summary>British Association, a metric series in numbered sizes.</summary>
    Ba,
}

/// <summary>A listed BSW, BSF or BA thread size.</summary>
public readonly record struct WhitworthThreadSize
{
    internal WhitworthThreadSize(WhitworthThreadSeries series, ushort thirtySeconds, ushort tpiEighths)
    {
        Series = series;
        ThirtySeconds = thirtySeconds;
        ThreadsPerInchEighths = tpiEighths;
    }

    internal WhitworthThreadSize(byte baNumber)
    {
        Series = WhitworthThreadSeries.Ba;
        BaNumber = baNumber;
    }

    /// <summary>The series of the size.</summary>
    public WhitworthThreadSeries Series { get; }
    /// <summary>The exact nominal diameter in thirty-seconds of an inch, when applicable.</summary>
    public ushort? ThirtySeconds { get; }
    /// <summary>Eight times the threads-per-inch count, when applicable.</summary>
    public ushort? ThreadsPerInchEighths { get; }
    /// <summary>The threads-per-inch count of an inch size.</summary>
    public double? ThreadsPerInch => ThreadsPerInchEighths / 8.0;
    /// <summary>The BA size number when applicable.</summary>
    public byte? BaNumber { get; }

    /// <summary>Whether H28 table 149 or 150 prints the size.</summary>
    public bool IsInHandbook => Series switch
    {
        WhitworthThreadSeries.Bsw => ThirtySeconds is >= 4 and <= 96,
        WhitworthThreadSeries.Bsf => ThirtySeconds is >= 6 and <= 48,
        _ => false,
    };

    /// <summary>Whether table 149 advises against using this size.</summary>
    public bool IsDiscouraged => Series == WhitworthThreadSeries.Bsw && ThirtySeconds == 22;

    /// <summary>The family part of the designation, without the series symbol.</summary>
    public string Nominal
    {
        get
        {
            if (BaNumber is { } ba)
                return ba.ToString(CultureInfo.InvariantCulture);
            if (ThirtySeconds is not { } diameter)
                return string.Empty;
            var whole = diameter / 32;
            var fraction = diameter % 32;
            if (fraction == 0)
                return whole.ToString(CultureInfo.InvariantCulture);
            var denominator = 32;
            while (fraction % 2 == 0)
            {
                fraction /= 2;
                denominator /= 2;
            }
            return whole == 0 ? FormattableString.Invariant($"{fraction}/{denominator}") : FormattableString.Invariant($"{whole}-{fraction}/{denominator}");
        }
    }

    /// <summary>Gets all fits available from the handbook tables for this size.</summary>
    public ImmutableArray<WhitworthThreadFit> AvailableFits => IsInHandbook ? WhitworthThreadGeometry.Fits : [];

    /// <summary>Gets the basic dimensions in inches for BSW and BSF or millimetres for BA.</summary>
    public WhitworthThreadBasicDimensions GetBasicDimensions() => BaNumber is { } ba ? WhitworthThreadGeometry.GetBaBasicDimensions(ba) :
        WhitworthThreadGeometry.GetInchBasicDimensions(this);

    /// <summary>Gets the basic internal minor diameter in millimetres, rounded to the catalogue's drill precision.</summary>
    public double GetDefaultTapDrill()
    {
        var minor = GetBasicDimensions().MinorDiameter;
        var millimetres = BaNumber.HasValue ? minor : minor * 25.4;
        return Math.Round(millimetres * 1000, MidpointRounding.AwayFromZero) / 1000;
    }

    /// <summary>Gets the fit limits of an inch size, optionally extending the H28 rule beyond the tables.</summary>
    /// <exception cref="KeyNotFoundException">The requested limits are unavailable from the selected source.</exception>
    public WhitworthThreadClassLimits GetClassLimits(WhitworthThreadFit fit, ThreadSide side, bool allowExtrapolation = false) =>
        WhitworthThreadGeometry.GetInchClassLimits(this, fit, side, allowExtrapolation);

    /// <summary>Gets the American truncated-form crest limits of an inch size.</summary>
    public WhitworthTruncatedCrests GetTruncatedCrests() => WhitworthThreadGeometry.GetTruncatedCrests(this);

    /// <summary>Builds a cutter in millimetres for the basic form or a handbook fit.</summary>
    public ThreadGroove GetGroove(ThreadSide side, WhitworthThreadFit? fit = null) => WhitworthThreadGeometry.GetGroove(this, side, fit);

    /// <summary>Formats the canonical designation, such as <c>7/32 BSF</c> or <c>2BA</c>.</summary>
    public override string ToString() => BaNumber.HasValue ? $"{Nominal}BA" : ThirtySeconds.HasValue ? $"{Nominal} {WhitworthThreadCatalogue.GetSymbol(Series)}" : string.Empty;
}

/// <summary>Finds BSW, BSF and BA sizes by designation or dimensions.</summary>
public static class WhitworthThreadCatalogue
{
    private static readonly ImmutableArray<WhitworthThreadSize> Bsw = BuildInchSizes(WhitworthThreadSeries.Bsw,
        [(2, 480), (3, 384), (4, 320), (6, 192), (8, 160), (10, 144), (12, 128), (14, 112), (16, 96), (18, 96), (20, 88), (22, 88),
         (24, 80), (28, 72), (32, 64), (36, 56), (40, 56), (48, 48), (56, 40), (64, 36), (72, 32), (80, 32), (88, 28), (96, 28),
         (104, 26), (112, 26), (120, 24), (128, 24), (136, 23), (144, 23), (152, 22), (160, 22), (168, 21), (176, 21), (184, 20), (192, 20)]);

    private static readonly ImmutableArray<WhitworthThreadSize> Bsf = BuildInchSizes(WhitworthThreadSeries.Bsf,
        [(6, 256), (7, 224), (8, 208), (9, 208), (10, 176), (12, 160), (14, 144), (16, 128), (18, 128), (20, 112), (22, 112),
         (24, 96), (26, 96), (28, 88), (32, 80), (36, 72), (40, 72), (44, 64), (48, 64), (52, 64), (56, 56), (64, 56), (72, 48),
         (80, 48), (88, 48), (96, 40), (112, 36), (120, 36), (128, 36), (136, 32)]);

    private static readonly ImmutableArray<WhitworthThreadSize> Ba = [.. Enumerable.Range(0, 26).Select(number => new WhitworthThreadSize((byte)number))];

    /// <summary>Gets the standard symbol of a series.</summary>
    public static string GetSymbol(WhitworthThreadSeries series) => series switch
    {
        WhitworthThreadSeries.Bsw => "BSW", WhitworthThreadSeries.Bsf => "BSF", WhitworthThreadSeries.Ba => "BA",
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The Whitworth series is unrecognized."),
    };

    /// <summary>Parses a series symbol or its full name, ignoring case.</summary>
    public static bool TryParseSeries(string? name, out WhitworthThreadSeries series)
    {
        var parsed = name?.Trim().ToUpperInvariant() switch
        {
            "BSW" or "BRITISH STANDARD WHITWORTH" => WhitworthThreadSeries.Bsw,
            "BSF" or "BRITISH STANDARD FINE" => WhitworthThreadSeries.Bsf,
            "BA" or "BRITISH ASSOCIATION" => WhitworthThreadSeries.Ba,
            _ => (WhitworthThreadSeries?)null,
        };
        series = parsed.GetValueOrDefault();
        return parsed.HasValue;
    }

    /// <summary>Gets the listed sizes of a series. BA starts at number zero, its largest size.</summary>
    public static ImmutableArray<WhitworthThreadSize> GetSizes(WhitworthThreadSeries series) => series switch
    {
        WhitworthThreadSeries.Bsw => Bsw, WhitworthThreadSeries.Bsf => Bsf, WhitworthThreadSeries.Ba => Ba,
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The Whitworth series is unrecognized."),
    };

    /// <summary>Looks up an exact nominal inch size in the requested inch series.</summary>
    public static bool TryFindInch(WhitworthThreadSeries series, ushort thirtySeconds, out WhitworthThreadSize size)
    {
        ImmutableArray<WhitworthThreadSize> candidates = series switch { WhitworthThreadSeries.Bsw => Bsw, WhitworthThreadSeries.Bsf => Bsf, _ => [] };
        foreach (var candidate in candidates)
        {
            if (candidate.ThirtySeconds != thirtySeconds)
                continue;
            size = candidate;
            return true;
        }
        size = default;
        return false;
    }

    /// <summary>Finds a BSW or BSF diameter within 0.00005 inch and its exact threads-per-inch count.</summary>
    public static bool TryFindInch(double diameterInches, double threadsPerInch, out WhitworthThreadSize size)
    {
        size = default;
        if (diameterInches is not (> 0 and <= 1000) || threadsPerInch is not (> 0 and <= 1000))
            return false;
        var units = (ushort)Math.Round(diameterInches * 32, MidpointRounding.AwayFromZero);
        if (Math.Abs(units / 32.0 - diameterInches) >= 5e-5)
            return false;
        foreach (var series in InchSeries)
        {
            if (TryFindInch(series, units, out var found) && found.ThreadsPerInch == threadsPerInch)
            {
                size = found;
                return true;
            }
        }
        return false;
    }

    /// <summary>Looks up an exact BA size number from 0 through 25.</summary>
    public static bool TryFindBa(byte number, out WhitworthThreadSize size)
    {
        size = number >= Ba.Length ? default : Ba[number];
        return number < Ba.Length;
    }

    /// <summary>Finds a BA diameter and pitch within 0.0005 millimetre of a listed size.</summary>
    public static bool TryFindBa(double diameterMillimetres, double pitchMillimetres, out WhitworthThreadSize size)
    {
        size = default;
        if (diameterMillimetres is not (> 0 and <= 1000) || pitchMillimetres is not (> 0 and <= 1000))
            return false;
        foreach (var candidate in Ba)
        {
            var basic = candidate.GetBasicDimensions();
            if (Math.Abs(basic.MajorDiameter - diameterMillimetres) >= 5e-4 || Math.Abs(basic.Pitch - pitchMillimetres) >= 5e-4)
                continue;
            size = candidate;
            return true;
        }
        return false;
    }

    /// <summary>Parses an inch designation with an optional pitch, or a numbered BA designation.</summary>
    public static bool TryParseDesignation(string? designation, out WhitworthThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var text = string.Join(' ', designation.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries)).AsSpan();
        if (text.StartsWith("BA", StringComparison.OrdinalIgnoreCase) || text.EndsWith("BA", StringComparison.OrdinalIgnoreCase))
        {
            var digits = text.EndsWith("BA", StringComparison.OrdinalIgnoreCase) ? text[..^2].Trim() : text[2..].Trim();
            return ThreadCatalogueParsing.TryReadDigits(digits, 10, out var number) && number <= byte.MaxValue && TryFindBa((byte)number, out size);
        }
        if (text.Length < 3 || !TryParseSeries(text[^3..].ToString(), out var series))
            return false;
        var head = text[..^3].Trim();
        if (TryReadSize(StripInchUnit(head), out var units) && TryFindInch(series, units, out size))
            return true;
        var split = head.LastIndexOf('-');
        if (split < 0 || !TryReadSize(StripInchUnit(head[..split]), out units) || !TryFindInch(series, units, out var candidate) ||
            !TryReadPitch(head[(split + 1)..].Trim(), out var eighths) || candidate.ThreadsPerInchEighths != eighths)
            return false;
        size = candidate;
        return true;
    }

    internal static ImmutableArray<WhitworthThreadSeries> InchSeries { get; } = [WhitworthThreadSeries.Bsw, WhitworthThreadSeries.Bsf];

    private static ImmutableArray<WhitworthThreadSize> BuildInchSizes(WhitworthThreadSeries series, (ushort Diameter, ushort Tpi)[] data) =>
        [.. data.Select(row => new WhitworthThreadSize(series, row.Diameter, row.Tpi))];

    private static ReadOnlySpan<char> StripInchUnit(ReadOnlySpan<char> text)
    {
        text = text.Trim();
        if (text.EndsWith("in", StringComparison.OrdinalIgnoreCase))
            return text[..^2].TrimEnd();
        return text.EndsWith("\"", StringComparison.Ordinal) ? text[..^1].TrimEnd() : text;
    }

    private static bool TryReadSize(ReadOnlySpan<char> text, out ushort units)
    {
        units = default;
        var separator = text.IndexOfAny('-', ' ');
        if (separator < 0 && !text.Contains('/'))
        {
            if (!ThreadCatalogueParsing.TryReadDigits(text, 10, out var whole) || whole is 0 or > ushort.MaxValue / 32)
                return false;
            units = (ushort)(whole * 32);
            return true;
        }
        ushort inches = 0;
        if (separator >= 0 && !ThreadCatalogueParsing.TryReadDigits(text[..separator].Trim(), 10, out inches))
            return false;
        return TryReadFraction(text[(separator + 1)..].Trim(), inches, 32, false, out units);
    }

    private static bool TryReadPitch(ReadOnlySpan<char> text, out ushort eighths)
    {
        eighths = default;
        if (text.IsEmpty || text.Length > 12 || text.Contains('\0'))
            return false;
        var separator = text.IndexOf(' ');
        if (separator >= 0)
            return ThreadCatalogueParsing.TryReadDigits(text[..separator], 10, out var whole) && TryReadFraction(text[(separator + 1)..], whole, 8, true, out eighths);
        if (!double.TryParse(text, NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out var value))
            return false;
        var scaled = value * 8;
        if (scaled is not (>= 1 and <= 8000) || Math.Truncate(scaled) != scaled)
            return false;
        eighths = (ushort)scaled;
        return true;
    }

    private static bool TryReadFraction(ReadOnlySpan<char> fraction, ushort whole, int scale, bool allowZero, out ushort result)
    {
        result = default;
        var slash = fraction.IndexOf('/');
        if (slash < 0 || !ThreadCatalogueParsing.TryReadDigits(fraction[..slash], 10, out var numerator) ||
            !ThreadCatalogueParsing.TryReadDigits(fraction[(slash + 1)..], 10, out var denominator) ||
            denominator == 0 || scale % denominator != 0 || numerator >= denominator || (!allowZero && numerator == 0))
            return false;
        var units = whole * scale + numerator * (scale / denominator);
        if (units > ushort.MaxValue)
            return false;
        result = (ushort)units;
        return true;
    }
}
