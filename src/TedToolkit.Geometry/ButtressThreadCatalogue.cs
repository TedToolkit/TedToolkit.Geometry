// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the H28 and DIN 513 size rules in solidcore/src/threads/buttress.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A buttress thread series.</summary>
public enum ButtressThreadSeries
{
    /// <summary>The inch series with 7-degree pressure and 45-degree clearance flanks.</summary>
    Inch,
    /// <summary>The metric S series with 3-degree pressure and 30-degree clearance flanks.</summary>
    Metric,
}

/// <summary>A preferred H28 pitch, stored in exact quarter threads per inch.</summary>
public readonly record struct ButtressThreadTpi
{
    private static readonly ImmutableArray<ushort> Counts = [80, 64, 48, 40, 32, 24, 20, 16, 12, 10, 8, 6, 5, 4];
    private static readonly ImmutableArray<ButtressThreadTpi> Pitches = [.. Counts.Select(count => new ButtressThreadTpi(count))];

    private ButtressThreadTpi(ushort quarters) => Quarters = quarters;

    /// <summary>Four times the number of threads per inch.</summary>
    public ushort Quarters { get; }
    /// <summary>The number of threads per inch.</summary>
    public double Value => Quarters / 4.0;
    /// <summary>Gets the preferred pitches from finest to coarsest.</summary>
    public static ImmutableArray<ButtressThreadTpi> All => Pitches;
    internal int Index => Counts.IndexOf(Quarters);

    /// <summary>Looks up a pitch in exact quarter threads per inch.</summary>
    public static bool TryFromQuarters(ushort quarters, out ButtressThreadTpi pitch)
    {
        var index = Counts.IndexOf(quarters);
        pitch = index < 0 ? default : Pitches[index];
        return index >= 0;
    }

    /// <summary>Looks up a pitch whose value exactly equals a preferred threads-per-inch count.</summary>
    public static bool TryFromValue(double threadsPerInch, out ButtressThreadTpi pitch)
    {
        var quarters = threadsPerInch * 4;
        pitch = default;
        return quarters is >= 4 and <= 80 && Math.Truncate(quarters) == quarters && TryFromQuarters((ushort)quarters, out pitch);
    }

    /// <summary>Formats the pitch in invariant decimal notation.</summary>
    public override string ToString() => Value.ToString("0.##", CultureInfo.InvariantCulture);
}

/// <summary>An inch buttress size with a preferred pitch, or a listed metric S size.</summary>
public readonly record struct ButtressThreadSize
{
    internal ButtressThreadSize(uint inchUnits, ButtressThreadTpi pitch)
    {
        InchTenThousandths = inchUnits;
        ThreadsPerInch = pitch;
    }

    internal ButtressThreadSize(ushort metricDiameter, TrapezoidalPitch pitch)
    {
        DiameterMillimetres = metricDiameter;
        MetricPitch = pitch;
    }

    /// <summary>The series of the size.</summary>
    public ButtressThreadSeries Series => MetricPitch.HasValue ? ButtressThreadSeries.Metric : ButtressThreadSeries.Inch;
    /// <summary>The inch diameter in units of 0.0001 inch, when applicable.</summary>
    public uint? InchTenThousandths { get; }
    /// <summary>The nominal diameter in whole millimetres, when applicable.</summary>
    public ushort? DiameterMillimetres { get; }
    /// <summary>The preferred pitch of an inch size.</summary>
    public ButtressThreadTpi? ThreadsPerInch { get; }
    /// <summary>The ISO 2902 pitch used by a metric size.</summary>
    public TrapezoidalPitch? MetricPitch { get; }
    /// <summary>The nominal major diameter in the series' unit.</summary>
    public double MajorDiameter => DiameterMillimetres is { } metric ? metric : InchTenThousandths.GetValueOrDefault() / 10000.0;
    /// <summary>Whether the inch diameter and pitch are preferred, or the metric size is listed.</summary>
    public bool IsListed => MetricPitch.HasValue ||
        (InchTenThousandths is { } units && units % UnifiedThreadNominalSize.UnitsPerSixteenth == 0 &&
            ButtressThreadCatalogue.IsPreferredDiameter(units / UnifiedThreadNominalSize.UnitsPerSixteenth) &&
            ButtressThreadCatalogue.IsSuggested(MajorDiameter, ThreadsPerInch.GetValueOrDefault()));

    /// <summary>Gets the nominal part of the designation.</summary>
    public string Nominal => DiameterMillimetres is { } mm ? mm.ToString(CultureInfo.InvariantCulture) :
        InchTenThousandths is { } units ? new UnifiedThreadNominalSize(units).Format(hyphenated: true) : string.Empty;

    /// <summary>Gets the three H28 inch classes, or an empty list for a metric size.</summary>
    public ImmutableArray<ButtressThreadClass> AvailableClasses => InchTenThousandths.HasValue ? ButtressThreadGeometry.Classes : [];

    /// <summary>Gets the basic form in the unit of this size.</summary>
    public ButtressThreadBasicDimensions GetBasicDimensions() => MetricPitch is { } metric
        ? ButtressThreadGeometry.GetMetricBasicDimensions(MajorDiameter, metric.Millimetres)
        : ButtressThreadGeometry.GetInchBasicDimensions(MajorDiameter, ThreadsPerInch.GetValueOrDefault().Value);

    /// <summary>Gets the inch size limits for a side and wall thickness.</summary>
    /// <exception cref="KeyNotFoundException">The size is metric and the reference defines no metric classes.</exception>
    public ButtressThreadClassLimits GetClassLimits(ButtressThreadClass toleranceClass, ThreadSide side, ButtressThreadWall wall = ButtressThreadWall.Adequate) =>
        ThreadsPerInch is { } pitch ? ButtressThreadGeometry.GetInchClassLimits(MajorDiameter, pitch.Value, toleranceClass, side, wall)
            : throw new KeyNotFoundException("Class limits are unavailable for this buttress size.");

    /// <summary>Formats the canonical designation, such as <c>1-1/8-16 BUTT</c> or <c>S22x5</c>.</summary>
    public override string ToString() => MetricPitch is { } metric ? $"S{Nominal}x{metric}" :
        ThreadsPerInch is { } inch ? $"{Nominal}-{inch} BUTT" : string.Empty;
}

/// <summary>Looks up H28 preferred inch buttress sizes and the DIN 513 S size selection.</summary>
public static class ButtressThreadCatalogue
{
    private static readonly ushort[] PreferredDiameterSixteenths =
        [8, 9, 10, 11, 12, 14, 16, 18, 20, 22, 24, 28, 32, 36, 40, 44, 48, 56,
         64, 72, 80, 88, 96, 112, 128, 144, 160, 176, 192, 224, 256, 288, 320, 352, 384];

    internal static ReadOnlySpan<ushort> RangeBounds => [8, 11, 16, 24, 40, 64, 96, 160, 256, 384];
    internal static readonly ImmutableArray<(byte First, byte Count)> SuggestedPitchWindows =
        [(0, 3), (1, 3), (1, 5), (1, 7), (1, 7), (2, 7), (3, 8), (3, 10), (4, 10)];

    private static readonly ImmutableArray<ButtressThreadSize> InchSizes =
        [.. from diameter in PreferredDiameterSixteenths
            from pitch in ButtressThreadTpi.All
            where IsSuggested(diameter / 16.0, pitch)
            select new ButtressThreadSize(diameter * UnifiedThreadNominalSize.UnitsPerSixteenth, pitch)];

    private static readonly ImmutableArray<ButtressThreadSize> MetricSizes =
        [.. from line in TrapezoidalThreadCatalogue.Plan
            from pitch in line.GetPitches()
            where IsMetricPair(line.DiameterMillimetres, pitch)
            select new ButtressThreadSize(line.DiameterMillimetres, pitch)];

    /// <summary>Gets the sizes by diameter, from the finest inch pitch or largest metric pitch at each diameter.</summary>
    public static ImmutableArray<ButtressThreadSize> GetSizes(ButtressThreadSeries series) => series switch
    {
        ButtressThreadSeries.Inch => InchSizes,
        ButtressThreadSeries.Metric => MetricSizes,
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The buttress series is unrecognized."),
    };

    /// <summary>Parses a series name or standard identifier without regard to case.</summary>
    public static bool TryParseSeries(string? name, out ButtressThreadSeries series)
    {
        var parsed = name?.Trim().ToLowerInvariant() switch
        {
            "inch buttress" or "inch" or "n butt" or "butt" or "ansi b1.9" or "buttress, inch" => ButtressThreadSeries.Inch,
            "metric buttress" or "metric" or "din 513" or "din513" or "s" or "buttress, metric" => ButtressThreadSeries.Metric,
            _ => (ButtressThreadSeries?)null,
        };
        series = parsed.GetValueOrDefault();
        return parsed.HasValue;
    }

    /// <summary>Finds the H28 tolerance row for a diameter in inches, with 0.000000001 inch of boundary slack.</summary>
    public static bool TryGetInchRange(double diameterInches, out int range)
    {
        range = -1;
        var bounds = RangeBounds;
        const double slack = 1e-9;
        if (!(diameterInches >= bounds[0] / 16.0 - slack && diameterInches <= bounds[^1] / 16.0 + slack))
            return false;
        for (var i = 1; i < bounds.Length; i++)
        {
            if (diameterInches > bounds[i] / 16.0 + slack)
                continue;
            range = i - 1;
            return true;
        }
        return false;
    }

    /// <summary>Whether H28 suggests a preferred pitch for the diameter's tolerance row.</summary>
    public static bool IsSuggested(double diameterInches, ButtressThreadTpi pitch) =>
        TryGetInchRange(diameterInches, out var range) && ContainsPitch(SuggestedPitchWindows[range], pitch);

    /// <summary>Creates an inch size between 0.5 and 24 inches at a preferred pitch, including unlisted pairs.</summary>
    public static bool TryCreateInch(uint diameterTenThousandths, ButtressThreadTpi pitch, out ButtressThreadSize size)
    {
        size = default;
        if (diameterTenThousandths is < 5000 or > 240000 || pitch.Index < 0)
            return false;
        size = new(diameterTenThousandths, pitch);
        return true;
    }

    /// <summary>Looks up a preferred inch size within 0.000000001 inch of the listed diameter.</summary>
    public static bool TryFindInch(double diameterInches, double threadsPerInch, out ButtressThreadSize size)
    {
        size = default;
        if (!TryGetInchRange(diameterInches, out _) || !ButtressThreadTpi.TryFromValue(threadsPerInch, out var pitch))
            return false;
        var units = (uint)Math.Round(diameterInches * 10000, MidpointRounding.AwayFromZero);
        if (Math.Abs(diameterInches - units / 10000.0) > 1e-9 || !TryCreateInch(units, pitch, out var candidate) || !candidate.IsListed)
            return false;
        size = candidate;
        return true;
    }

    /// <summary>Whether the ISO 2902 selection rule gives this metric pair before the five held-out pairs are excluded.</summary>
    public static bool IsMetricRulePair(ushort diameterMillimetres, TrapezoidalPitch pitch) =>
        diameterMillimetres is >= 10 and not 11 && pitch.Micrometres != 1500 && TrapezoidalThreadCatalogue.TryFind(diameterMillimetres, pitch, out _);

    /// <summary>Looks up a metric size within 0.000000001 millimetre of the listed values.</summary>
    public static bool TryFindMetric(double diameterMillimetres, double pitchMillimetres, out ButtressThreadSize size)
    {
        size = default;
        if (diameterMillimetres is not (> 0 and <= 10000) || !TrapezoidalPitch.TryFromMillimetres(pitchMillimetres, out var pitch))
            return false;
        var whole = Math.Round(diameterMillimetres, MidpointRounding.AwayFromZero);
        if (Math.Abs(diameterMillimetres - whole) > 1e-9 || !IsMetricPair((ushort)whole, pitch))
            return false;
        size = new((ushort)whole, pitch);
        return true;
    }

    /// <summary>Looks up an invariant inch buttress or metric S designation, ignoring case.</summary>
    public static bool TryParseDesignation(string? designation, out ButtressThreadSize size)
    {
        size = default;
        var text = designation.AsSpan().Trim();
        if (text.Length is 0 or > 40)
            return false;
        if (text[0] is 'S' or 's')
        {
            var separator = text.IndexOfAny('x', 'X');
            if (separator < 0 || !TryReadUnsigned(text[1..separator].Trim(), out var diameter) || diameter > ushort.MaxValue ||
                !TryReadDecimal(text[(separator + 1)..].Trim(), 3, 1000, out var micrometres) ||
                !TrapezoidalPitch.TryFromMicrometres(micrometres, out var pitch) || !IsMetricPair((ushort)diameter, pitch))
                return false;
            size = new((ushort)diameter, pitch);
            return true;
        }

        foreach (var suffix in InchSuffixes)
        {
            if (!text.EndsWith(suffix, StringComparison.OrdinalIgnoreCase))
                continue;
            var head = text[..^suffix.Length].Trim();
            var hyphen = head.LastIndexOf('-');
            if (hyphen < 0 || !TryReadInches(head[..hyphen].Trim(), out var units) ||
                !TryReadPitch(head[(hyphen + 1)..].Trim(), out var pitch))
                return false;
            return TryCreateInch(units, pitch, out size);
        }
        return false;
    }

    private static readonly string[] InchSuffixes = ["PUSH-BUTT", "PULL-BUTT", "N BUTT", "BUTT"];

    internal static bool IsPreferredDiameter(uint sixteenths) => sixteenths <= 384 &&
        Array.BinarySearch(PreferredDiameterSixteenths, (ushort)sixteenths) >= 0;

    internal static bool ContainsPitch((byte First, byte Count) window, ButtressThreadTpi pitch) =>
        pitch.Index >= window.First && pitch.Index < window.First + window.Count;

    private static bool IsMetricPair(ushort diameter, TrapezoidalPitch pitch) => IsMetricRulePair(diameter, pitch) &&
        !(pitch.Micrometres == 18000 && diameter is 180 or 185 or 190 or 195 or 200);

    private static bool TryReadInches(ReadOnlySpan<char> text, out uint units) => text.Contains('/')
        ? TryReadFraction(text, 10000, out units) : TryReadDecimal(text, 4, 10000, out units);

    private static bool TryReadPitch(ReadOnlySpan<char> text, out ButtressThreadTpi pitch)
    {
        pitch = default;
        if (text.Contains('/'))
            return TryReadFraction(text, 4, out var quarters) && quarters <= ushort.MaxValue && ButtressThreadTpi.TryFromQuarters((ushort)quarters, out pitch);
        return TryReadDecimal(text, 2, 100, out var hundredths) && hundredths % 25 == 0 && hundredths / 25 <= ushort.MaxValue &&
            ButtressThreadTpi.TryFromQuarters((ushort)(hundredths / 25), out pitch);
    }

    private static bool TryReadDecimal(ReadOnlySpan<char> text, int places, uint scale, out uint units)
    {
        units = 0;
        var point = text.IndexOf('.');
        var wholeText = point < 0 ? text : text[..point];
        var fractionText = point < 0 ? default : text[(point + 1)..];
        if (wholeText.Length > 6 || fractionText.Length > places || (wholeText.IsEmpty && fractionText.IsEmpty))
            return false;
        uint whole = 0;
        uint fraction = 0;
        if ((!wholeText.IsEmpty && !uint.TryParse(wholeText, NumberStyles.None, CultureInfo.InvariantCulture, out whole)) ||
            (!fractionText.IsEmpty && !uint.TryParse(fractionText, NumberStyles.None, CultureInfo.InvariantCulture, out fraction)) || text.Contains('\0'))
            return false;
        for (var i = fractionText.Length; i < places; i++)
            fraction *= 10;
        var result = (ulong)whole * scale + fraction;
        if (result > uint.MaxValue)
            return false;
        units = (uint)result;
        return true;
    }

    private static bool TryReadFraction(ReadOnlySpan<char> text, uint scale, out uint units)
    {
        units = 0;
        var slash = text.IndexOf('/');
        var left = text[..slash].Trim();
        var separator = left.LastIndexOfAny(' ', '-');
        uint whole = 0;
        if ((separator >= 0 && !TryReadUnsigned(left[..separator].Trim(), out whole)) ||
            !TryReadUnsigned(left[(separator + 1)..].Trim(), out var numerator) ||
            !TryReadUnsigned(text[(slash + 1)..].Trim(), out var denominator) || numerator == 0 || numerator >= denominator)
            return false;
        var part = (ulong)numerator * scale;
        var result = (ulong)whole * scale + part / denominator;
        if (part % denominator != 0 || result > uint.MaxValue)
            return false;
        units = (uint)result;
        return true;
    }

    private static bool TryReadUnsigned(ReadOnlySpan<char> text, out uint number) =>
        uint.TryParse(text, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out number) &&
        !text.IsEmpty && text[0] != '-' && !text.Contains('\0');
}
