// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the listed series in solidcore/src/threads/metric.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Looks up the standard nominal M and MJ metric thread sizes.</summary>
public static class MetricThreadCatalogue
{
    private static ReadOnlySpan<int> SmallIsoDiameters =>
    [
        100, 110, 120, 140, 160, 180, 200, 220, 250, 300, 350, 400, 450, 500, 550, 600, 700, 800, 900,
        1000, 1100, 1200, 1400, 1500, 1600, 1700, 1800, 2000, 2200, 2400, 2500, 2600, 2700, 2800, 3000,
        3200, 3300, 3500, 3600, 3800, 3900, 4000, 4200, 4500, 4800, 5000, 5200, 5500, 5600, 5800, 6000,
        6200, 6400, 6500, 6800, 7000, 7200, 7500, 7600, 7800, 8000, 8200,
    ];

    private static ReadOnlySpan<int> NoIsoCoarsePitch =>
        [550, 1500, 1700, 2500, 2600, 2800, 3200, 3500, 3800, 4000, 5000, 5500, 5800, 6200, 6500];

    private static readonly (int From, int Pitch)[] CoarsePitchSteps =
    [
        (100, 25), (140, 30), (160, 35), (200, 40), (220, 45), (300, 50), (350, 60), (400, 70), (450, 75),
        (500, 80), (600, 100), (800, 125), (1000, 150), (1200, 175), (1400, 200), (1800, 250), (2400, 300),
        (3000, 350), (3600, 400), (4200, 450), (4800, 500), (5600, 550), (6400, 600),
    ];

    private static readonly (int Pitch, int From, int To)[] FinePitchRanges =
    [
        (20, 100, 180), (25, 200, 220), (35, 250, 350), (50, 400, 550), (75, 600, 1100),
        (100, 800, 3000), (125, 1000, 1400), (150, 1200, 8000), (200, 1800, 15000), (300, 3000, 25000),
        (400, 4200, 30000), (600, 7000, 30000), (800, 12500, 30000),
    ];

    private static readonly (int Diameter, int Pitch)[] MissingFineSizes = [(1100, 125), (3200, 300), (5000, 400), (7500, 600)];

    private static ReadOnlySpan<int> MjFastenerDiameters =>
    [
        160, 200, 250, 300, 350, 400, 500, 600, 700, 800, 1000, 1200, 1400, 1600, 1800, 2000, 2200,
        2400, 2700, 3000, 3300, 3600, 3900, 4200, 4800, 5600, 6400, 7200, 8000, 9000, 10000,
    ];

    private static ReadOnlySpan<int> NoMjCoarsePitch => [1800, 2200, 2700, 3300, 3900];

    private static readonly (int From, int Pitch)[] MjFinePitchSteps = [(800, 100), (1000, 125), (1400, 150), (2400, 200)];

    private static readonly (int Diameter, int Pitch)[] MjScrewSizes =
    [
        (1000, 75), (1100, 125), (1200, 100), (1500, 100), (1700, 100), (2000, 100), (2500, 150), (3000, 150),
        (3500, 150), (4000, 150), (4500, 150), (5000, 150), (5500, 150), (6000, 150), (6500, 150), (7000, 150),
        (7500, 150), (8000, 150), (8500, 200), (9500, 200), (10500, 200), (11000, 200), (12000, 200), (13000, 200),
        (14000, 200), (15000, 200), (16000, 300), (17000, 300), (18000, 300), (19000, 300), (20000, 300),
    ];

    private static readonly MetricThreadSeries[] SeriesOrder =
        [MetricThreadSeries.Coarse, MetricThreadSeries.Fine, MetricThreadSeries.MjFastener, MetricThreadSeries.MjScrew];

    private static readonly ImmutableArray<MetricThreadSize>[] ListedSizes =
        [GetIsoSizes(MetricThreadSeries.Coarse), GetIsoSizes(MetricThreadSeries.Fine), GetMjFastenerSizes(), GetMjScrewSizes()];

    /// <summary>Gets a series' published sizes ordered by increasing diameter and then decreasing pitch.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The series is unrecognized.</exception>
    public static ImmutableArray<MetricThreadSize> GetSizes(MetricThreadSeries series) =>
        IsKnownSeries(series) ? ListedSizes[(int)series] : throw new ArgumentOutOfRangeException(nameof(series), series, "The series is unrecognized.");

    /// <summary>Gets the published series name used in the metric catalogue.</summary>
    public static string GetSeriesName(MetricThreadSeries series) => series switch
    {
        MetricThreadSeries.Coarse => "M coarse",
        MetricThreadSeries.Fine => "M fine",
        MetricThreadSeries.MjFastener => "MJ fastener",
        MetricThreadSeries.MjScrew => "MJ screw",
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The series is unrecognized."),
    };

    /// <summary>Parses a series name using case-insensitive matching and ignoring surplus whitespace.</summary>
    public static bool TryParseSeries(string? name, out MetricThreadSeries series)
    {
        series = default;
        if (name is null)
            return false;
        name = string.Join(' ', name.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries));
        foreach (var candidate in SeriesOrder)
        {
            if (string.Equals(name, GetSeriesName(candidate), StringComparison.OrdinalIgnoreCase))
            {
                series = candidate;
                return true;
            }
        }
        return false;
    }

    /// <summary>Finds a listed diameter and pitch in one series, allowing a difference below <c>1e-9</c> mm when matching hundredths.</summary>
    public static bool TryFind(MetricThreadSeries series, double diameter, double pitch, out MetricThreadSize size) =>
        TryFindListed(series, ThreadNumberRounding.MatchPositiveHundredths(diameter), ThreadNumberRounding.MatchPositiveHundredths(pitch), out size);

    /// <summary>Finds a listed diameter and pitch in the series that use the specified profile.</summary>
    public static bool TryFind(MetricThreadForm form, double diameter, double pitch, out MetricThreadSize size) =>
        TryFindListed(form, ThreadNumberRounding.MatchPositiveHundredths(diameter), ThreadNumberRounding.MatchPositiveHundredths(pitch), out size);

    /// <summary>Looks up a metric designation such as <c>M8</c>, <c>M8x1</c> or <c>MJ6x1</c>.</summary>
    /// <remarks>A designation without a pitch names an M coarse thread. Decimal commas and the multiplication sign are accepted.</remarks>
    public static bool TryParseDesignation(string? designation, out MetricThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var compact = string.Concat(designation.Where(character => !char.IsWhiteSpace(character))).AsSpan();
        var form = compact.StartsWith("MJ", StringComparison.OrdinalIgnoreCase) ? MetricThreadForm.Mj : MetricThreadForm.M;
        if (compact.IsEmpty || compact[0] is not ('M' or 'm'))
            return false;
        var dimensions = compact[(form == MetricThreadForm.Mj ? 2 : 1)..];
        var separator = dimensions.IndexOfAny('x', 'X', '×');
        if (separator < 0)
        {
            return form == MetricThreadForm.M && TryReadHundredths(dimensions, out var diameter)
                && TryFindListed(MetricThreadSeries.Coarse, diameter, StepPitch(CoarsePitchSteps, diameter), out size);
        }
        return TryReadHundredths(dimensions[..separator], out var major) && TryReadHundredths(dimensions[(separator + 1)..], out var pitch)
            && TryFindListed(form, major, pitch, out size);
    }

    internal static MetricThreadForm GetForm(MetricThreadSeries series) =>
        series is MetricThreadSeries.Coarse or MetricThreadSeries.Fine ? MetricThreadForm.M : MetricThreadForm.Mj;

    private static bool IsKnownSeries(MetricThreadSeries series) => series is >= MetricThreadSeries.Coarse and <= MetricThreadSeries.MjScrew;

    private static bool TryFindListed(MetricThreadForm form, int diameter, int pitch, out MetricThreadSize size)
    {
        foreach (var series in SeriesOrder)
        {
            if (GetForm(series) == form && TryFindListed(series, diameter, pitch, out size))
                return true;
        }
        size = default;
        return false;
    }

    private static bool TryFindListed(MetricThreadSeries series, int diameter, int pitch, out MetricThreadSize size)
    {
        if (pitch == 0 || !IsMember(series, diameter, pitch))
        {
            size = default;
            return false;
        }
        size = new(series, diameter, pitch);
        return true;
    }

    private static bool IsMember(MetricThreadSeries series, int diameter, int pitch) => series switch
    {
        MetricThreadSeries.Coarse => IsIsoDiameter(diameter) && diameter <= 6800 && !NoIsoCoarsePitch.Contains(diameter)
            && StepPitch(CoarsePitchSteps, diameter) == pitch,
        MetricThreadSeries.Fine => IsIsoDiameter(diameter) && IsIsoFineSize(diameter, pitch),
        MetricThreadSeries.MjFastener => MjFastenerDiameters.Contains(diameter) &&
            ((!NoMjCoarsePitch.Contains(diameter) && StepPitch(CoarsePitchSteps, diameter) == pitch) || StepPitch(MjFinePitchSteps, diameter) == pitch),
        MetricThreadSeries.MjScrew => MjScrewSizes.AsSpan().Contains((diameter, pitch)),
        _ => false,
    };

    private static bool IsIsoDiameter(int diameter) =>
        SmallIsoDiameters.Contains(diameter) || (diameter is >= 8500 and <= 30000 && diameter % 500 == 0);

    private static bool IsIsoFineSize(int diameter, int pitch)
    {
        if (diameter is 2600 or 3500 or 3800)
            return pitch == 150;
        if (diameter is 7800 or 8200)
            return pitch == 200;
        if (MissingFineSizes.AsSpan().Contains((diameter, pitch)) || (pitch == 800 && diameter != 12500 && diameter % 1000 != 0))
            return false;
        foreach (var row in FinePitchRanges)
        {
            if (row.Pitch == pitch)
                return diameter >= row.From && diameter <= row.To;
        }
        return false;
    }

    private static int StepPitch(ReadOnlySpan<(int From, int Pitch)> steps, int diameter)
    {
        for (var i = steps.Length - 1; i >= 0; i--)
        {
            if (diameter >= steps[i].From)
                return steps[i].Pitch;
        }
        return 0;
    }

    private static ImmutableArray<MetricThreadSize> GetIsoSizes(MetricThreadSeries series)
    {
        var sizes = ImmutableArray.CreateBuilder<MetricThreadSize>();
        foreach (var diameter in SmallIsoDiameters)
            AddDiameter(diameter);
        for (var diameter = 8500; diameter <= 30000; diameter += 500)
            AddDiameter(diameter);
        return sizes.ToImmutable();

        void AddDiameter(int diameter)
        {
            if (series == MetricThreadSeries.Coarse)
            {
                if (TryFindListed(series, diameter, StepPitch(CoarsePitchSteps, diameter), out var coarse))
                    sizes.Add(coarse);
                return;
            }
            for (var i = FinePitchRanges.Length - 1; i >= 0; i--)
            {
                if (TryFindListed(series, diameter, FinePitchRanges[i].Pitch, out var fine))
                    sizes.Add(fine);
            }
        }
    }

    private static ImmutableArray<MetricThreadSize> GetMjFastenerSizes()
    {
        var sizes = ImmutableArray.CreateBuilder<MetricThreadSize>();
        const MetricThreadSeries series = MetricThreadSeries.MjFastener;
        foreach (var diameter in MjFastenerDiameters)
        {
            var coarse = StepPitch(CoarsePitchSteps, diameter);
            var fine = StepPitch(MjFinePitchSteps, diameter);
            if (TryFindListed(series, diameter, Math.Max(coarse, fine), out var first))
                sizes.Add(first);
            if (coarse != fine && TryFindListed(series, diameter, Math.Min(coarse, fine), out var second))
                sizes.Add(second);
        }
        return sizes.ToImmutable();
    }

    private static ImmutableArray<MetricThreadSize> GetMjScrewSizes() =>
        [.. MjScrewSizes.Select(pair => new MetricThreadSize(MetricThreadSeries.MjScrew, pair.Diameter, pair.Pitch))];

    private static bool TryReadHundredths(ReadOnlySpan<char> text, out int hundredths)
    {
        hundredths = 0;
        var point = text.IndexOfAny('.', ',');
        var whole = point >= 0 ? text[..point] : text;
        var fraction = point >= 0 ? text[(point + 1)..] : ReadOnlySpan<char>.Empty;
        if ((whole.IsEmpty && fraction.IsEmpty) || fraction.Length > 36)
            return false;
        Int128 coefficient = 0;
        if (!TryAccumulate(whole, ref coefficient) || !TryAccumulate(fraction, ref coefficient))
            return false;
        for (var places = fraction.Length; places > 2; places--)
        {
            if (coefficient % 10 != 0)
                return false;
            coefficient /= 10;
        }
        for (var places = fraction.Length; places < 2; places++)
        {
            if (coefficient > int.MaxValue / 10)
                return false;
            coefficient *= 10;
        }
        if (coefficient <= 0 || coefficient > int.MaxValue)
            return false;
        hundredths = (int)coefficient;
        return true;
    }

    private static bool TryAccumulate(ReadOnlySpan<char> digits, ref Int128 coefficient)
    {
        foreach (var character in digits)
        {
            if (!char.IsAsciiDigit(character))
                return false;
            var digit = character - '0';
            if (coefficient > (Int128.MaxValue - (uint)digit) / 10)
                return false;
            coefficient = coefficient * 10 + (uint)digit;
        }
        return true;
    }
}
