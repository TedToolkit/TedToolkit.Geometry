// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tapped-hole catalogue for screw-thread inserts in solidcore/src/threads/sti.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A catalogue series of screw-thread insert tapped holes.</summary>
public enum StiThreadSeries
{
    /// <summary>Holes for Unified coarse screws.</summary>
    InchCoarse,
    /// <summary>Holes for Unified fine screws.</summary>
    InchFine,
    /// <summary>Additional inch sizes from the MS33537E sheet.</summary>
    InchOther,
    /// <summary>Holes for ISO metric coarse screws.</summary>
    MetricCoarse,
    /// <summary>Holes for ISO metric fine screws.</summary>
    MetricFine,
}

/// <summary>The length unit of a screw-thread insert size.</summary>
public enum StiThreadUnit
{
    /// <summary>Inch.</summary>
    Inch,
    /// <summary>Millimetre.</summary>
    Millimetre,
}

/// <summary>The basic diameters of a tapped hole, in the size's unit.</summary>
/// <param name="Unit">The unit of all dimensions.</param>
/// <param name="NominalDiameter">The nominal diameter of the screw that the insert takes.</param>
/// <param name="Pitch">The axial thread pitch.</param>
/// <param name="MajorDiameter">The basic hole thread major diameter.</param>
/// <param name="PitchDiameter">The basic hole thread pitch diameter.</param>
/// <param name="MinorDiameter">The basic hole thread minor diameter.</param>
public readonly record struct StiThreadBasicDimensions(StiThreadUnit Unit, double NominalDiameter, double Pitch,
    double MajorDiameter, double PitchDiameter, double MinorDiameter);

/// <summary>A listed tapped hole for a screw-thread insert.</summary>
public readonly record struct StiThreadSize
{
    private static readonly ImmutableArray<StiThreadClass> InchClasses = [StiThreadClass.B2, StiThreadClass.B3];

    // The inch catalogue stores ten-thousandths and whole thread counts. Metric stores tenths and hundredths.
    private readonly uint _nominal;
    private readonly ushort _pitchOrCount;

    internal StiThreadSize(StiThreadSeries series, uint nominal, ushort pitchOrCount)
    {
        Series = series;
        _nominal = nominal;
        _pitchOrCount = pitchOrCount;
    }

    /// <summary>The catalogue series that contains this size.</summary>
    public StiThreadSeries Series { get; }

    /// <summary>The length unit of this size.</summary>
    public StiThreadUnit Unit => Series is <= StiThreadSeries.InchOther ? StiThreadUnit.Inch : StiThreadUnit.Millimetre;

    /// <summary>The nominal major diameter of the screw that the insert takes, in the size's unit.</summary>
    public double NominalDiameter => Unit == StiThreadUnit.Inch ? _nominal / 10_000.0 : _nominal / 10.0;

    /// <summary>The axial pitch in the size's unit.</summary>
    public double Pitch => Unit == StiThreadUnit.Inch ? 1.0 / _pitchOrCount : _pitchOrCount / 100.0;

    /// <summary>The number of threads per inch for an inch size, or null for a metric size.</summary>
    public ushort? ThreadsPerInch => Unit == StiThreadUnit.Inch ? _pitchOrCount : null;

    /// <summary>The corresponding Unified screw, when the inch size and pitch are listed in that catalogue.</summary>
    public UnifiedThreadSize? UnifiedScrew => ThreadsPerInch is ushort tpi && UnifiedThreadCatalogue.TryFind(NominalDiameter, tpi, out var screw)
        ? screw
        : null;

    /// <summary>Indicates whether MS33537E marks the size inactive for new designs.</summary>
    public bool IsInactiveForNewDesign => _nominal == 10_000 && ThreadsPerInch == 14;

    /// <summary>Gets the basic tapped-hole diameters in this size's unit.</summary>
    /// <exception cref="InvalidOperationException">The size is uninitialized.</exception>
    public StiThreadBasicDimensions GetBasicDimensions()
    {
        if (_nominal == 0 || _pitchOrCount == 0)
            throw new InvalidOperationException("The STI size is uninitialized.");
        var nominal = NominalDiameter;
        var pitch = Pitch;
        return new(Unit, nominal, pitch, nominal + 1.299038 * pitch, nominal + .649519 * pitch, nominal + .216506 * pitch);
    }

    /// <summary>Gets the MS33537E fit classes for this size. The metric catalogue gives basic dimensions only.</summary>
    public ImmutableArray<StiThreadClass> GetAvailableClasses() => Unit == StiThreadUnit.Inch ? InchClasses : [];

    /// <summary>Gets the MS33537E limits of an inch tapped hole, in inches.</summary>
    /// <exception cref="KeyNotFoundException">The catalogue gives no limits for the metric size.</exception>
    public StiThreadClassLimits GetClassLimits(StiThreadClass toleranceClass, bool useSpecificationValues = true) =>
        ThreadsPerInch is ushort tpi ? StiThreadGeometry.GetInchClassLimits(NominalDiameter, tpi, toleranceClass, useSpecificationValues)
            : throw new KeyNotFoundException("The metric STI catalogue gives only basic hole dimensions.");

    /// <summary>Builds the basic or class-modelled cutting groove in millimetres.</summary>
    public ThreadGroove GetGroove(ThreadSide side, StiThreadClass? toleranceClass = null) =>
        StiThreadGeometry.GetGroove(this, side, toleranceClass);

    /// <summary>Formats the nominal screw size and pitch used in the designation.</summary>
    public string FormatNominal() => Unit == StiThreadUnit.Inch
        ? FormattableString.Invariant($"{new UnifiedThreadNominalSize(_nominal).Format(hyphenated: true)}-{_pitchOrCount}")
        : FormattableString.Invariant($"M{NominalDiameter:0.#}x{Pitch:0.##}");

    /// <summary>Formats the nominal screw size followed by the STI suffix.</summary>
    public override string ToString() => _nominal == 0 ? string.Empty : $"{FormatNominal()} STI";
}

/// <summary>Looks up published tapped hole sizes for screw-thread inserts.</summary>
public static class StiThreadCatalogue
{
    private static readonly string[] Names = ["STI inch coarse", "STI inch fine", "STI inch other", "STI metric coarse", "STI metric fine"];
    private static readonly ImmutableArray<StiThreadSeries> SeriesOrder = [.. Enum.GetValues<StiThreadSeries>()];
    private static readonly (uint Nominal, ushort Count)[] OtherInch =
        [(8125, 16), (10625, 12), (11875, 12), (13125, 12), (16250, 12), (18750, 12), (22500, 12), (25000, 12)];

    private static readonly (uint Nominal, ushort Pitch)[] FineMetric =
    [
        (80, 100), (100, 100), (100, 125), (120, 125), (120, 150), (140, 150), (160, 150), (180, 150), (200, 150),
        (220, 150), (180, 200), (200, 200), (220, 200), (240, 200), (270, 200), (300, 200), (330, 200), (390, 200), (360, 300), (390, 300),
    ];

    private static readonly ImmutableArray<StiThreadSize>[] Members = BuildMembers();

    /// <summary>Gets all five catalogue series in specification order.</summary>
    public static ImmutableArray<StiThreadSeries> Series => SeriesOrder;

    /// <summary>Gets the published name of the series.</summary>
    public static string GetSeriesName(StiThreadSeries series) => Names[GetSeriesIndex(series)];

    /// <summary>Parses the published series name, ignoring surrounding whitespace and case.</summary>
    public static bool TryParseSeries(string? text, out StiThreadSeries series)
    {
        var name = text?.Trim();
        var i = name is not null && name.All(char.IsAscii) ? Array.FindIndex(Names, value => value.Equals(name, StringComparison.OrdinalIgnoreCase)) : -1;
        series = i >= 0 ? (StiThreadSeries)i : default;
        return i >= 0;
    }

    /// <summary>Gets the sizes of a series, ordered by diameter and thread count or pitch.</summary>
    public static ImmutableArray<StiThreadSize> GetSizes(StiThreadSeries series) => Members[GetSeriesIndex(series)];

    /// <summary>Looks up a listed inch hole by the screw diameter within 0.00005 inch and the exact thread count.</summary>
    public static bool TryFindInch(double nominalDiameter, double threadsPerInch, out StiThreadSize size)
    {
        size = default;
        if (!UnifiedThreadGeometry.IsSupportedDimension(nominalDiameter) || !UnifiedThreadGeometry.IsSupportedDimension(threadsPerInch))
            return false;
        for (var i = (int)StiThreadSeries.InchCoarse; i <= (int)StiThreadSeries.InchOther; i++)
        foreach (var candidate in Members[i])
        {
            if (candidate.ThreadsPerInch == threadsPerInch && Math.Abs(candidate.NominalDiameter - nominalDiameter) < 0.00005)
            {
                size = candidate;
                return true;
            }
        }
        return false;
    }

    /// <summary>Looks up a listed metric hole by the screw diameter and pitch, each within 0.0005 millimetre.</summary>
    public static bool TryFindMetric(double nominalDiameter, double pitch, out StiThreadSize size)
    {
        size = default;
        if (nominalDiameter is not (> 0 and <= 25_400) || pitch is not (> 0 and <= 25_400))
            return false;
        for (var i = (int)StiThreadSeries.MetricCoarse; i <= (int)StiThreadSeries.MetricFine; i++)
        foreach (var candidate in Members[i])
        {
            if (Math.Abs(candidate.NominalDiameter - nominalDiameter) < .0005 && Math.Abs(candidate.Pitch - pitch) < .0005)
            {
                size = candidate;
                return true;
            }
        }
        return false;
    }

    /// <summary>Looks up a nominal screw designation that ends in <c>STI</c>, ignoring case and extra spaces.</summary>
    public static bool TryParseDesignation(string? designation, out StiThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var normalized = string.Join(' ', designation.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries));
        if (!normalized.All(char.IsAscii) || !normalized.EndsWith("STI", StringComparison.OrdinalIgnoreCase))
            return false;
        var body = normalized.AsSpan()[..^3].Trim();
        if (body.IsEmpty)
            return false;
        if (body[0] is 'M' or 'm')
        {
            var x = body.IndexOfAny('x', 'X');
            return x >= 0 && double.TryParse(body[1..x], NumberStyles.Float, CultureInfo.InvariantCulture, out var diameter) &&
                double.TryParse(body[(x + 1)..], NumberStyles.Float, CultureInfo.InvariantCulture, out var pitch) &&
                TryFindMetric(diameter, pitch, out size);
        }

        var hyphen = body.LastIndexOf('-');
        if (hyphen < 0 || !UnifiedThreadNominalSize.TryParse(body[..hyphen].ToString(), out var nominal))
            return false;
        var tpi = body[(hyphen + 1)..].Trim();
        return !tpi.Contains('\0') && ushort.TryParse(tpi, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out var count) &&
            TryFindInch(nominal.Inches, count, out size);
    }

    private static ImmutableArray<StiThreadSize>[] BuildMembers()
    {
        var coarse = UnifiedThreadCatalogue.GetSizes(UnifiedThreadSeries.Unc)
            .Where(size => size.Nominal.TenThousandths <= 15_000 && size.Tpi.Halves % 2 == 0)
            .Select(size => new StiThreadSize(StiThreadSeries.InchCoarse, size.Nominal.TenThousandths, (ushort)(size.Tpi.Halves / 2)));
        var fine = UnifiedThreadCatalogue.GetSizes(UnifiedThreadSeries.Unf)
            .Where(size => size.Nominal.TenThousandths is >= 860 and <= 15_000 && size.Nominal.Number is not (5 or 12) && size.Tpi.Halves % 2 == 0)
            .Select(size => new StiThreadSize(StiThreadSeries.InchFine, size.Nominal.TenThousandths, (ushort)(size.Tpi.Halves / 2)))
            .Append(new StiThreadSize(StiThreadSeries.InchFine, 10_000, 14)).OrderBy(size => size.NominalDiameter).ThenBy(size => size.ThreadsPerInch);
        var metricCoarse = MetricThreadCatalogue.GetSizes(MetricThreadSeries.Coarse)
            .Where(size => size.DiameterHundredths is >= 200 and <= 2700 && size.DiameterHundredths is not (450 or 900 or 1100) &&
                size.DiameterHundredths % 10 == 0)
            .Select(size => new StiThreadSize(StiThreadSeries.MetricCoarse, (uint)(size.DiameterHundredths / 10), (ushort)size.PitchHundredths));
        var metricFine = FineMetric.OrderBy(row => row.Nominal).ThenBy(row => row.Pitch)
            .Select(row => new StiThreadSize(StiThreadSeries.MetricFine, row.Nominal, row.Pitch));
        return
        [
            [.. coarse], [.. fine], [.. OtherInch.Select(row => new StiThreadSize(StiThreadSeries.InchOther, row.Nominal, row.Count))],
            [.. metricCoarse], [.. metricFine],
        ];
    }

    private static int GetSeriesIndex(StiThreadSeries series) => (uint)series < (uint)Names.Length ? (int)series
        : throw new ArgumentOutOfRangeException(nameof(series), series, "The STI thread series is unrecognized.");
}
