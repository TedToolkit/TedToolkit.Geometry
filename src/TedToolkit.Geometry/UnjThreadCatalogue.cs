// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the nominal UNJ series and designations in solidcore/src/threads/unj.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A series of Unified inch threads with a controlled external root radius.</summary>
public enum UnjThreadSeries
{
    /// <summary>Coarse UNJC.</summary>
    Unjc,
    /// <summary>Fine UNJF.</summary>
    Unjf,
    /// <summary>Extra-fine UNJEF.</summary>
    Unjef,
    /// <summary>Constant 8 threads per inch.</summary>
    Unj8,
    /// <summary>Constant 12 threads per inch.</summary>
    Unj12,
    /// <summary>Constant 16 threads per inch.</summary>
    Unj16,
}

/// <summary>A listed UNJ size, linked to the Unified thread that supplies its basic major diameter and pitch tolerance.</summary>
public readonly record struct UnjThreadSize
{
    internal UnjThreadSize(UnjThreadSeries series, UnifiedThreadSize unifiedSize)
    {
        Series = series;
        UnifiedSize = unifiedSize;
    }

    /// <summary>The UNJ series that contains the size.</summary>
    public UnjThreadSeries Series { get; }

    /// <summary>The corresponding Unified size used for the engagement and pitch tolerance.</summary>
    public UnifiedThreadSize UnifiedSize { get; }

    /// <summary>The exact nominal major diameter.</summary>
    public UnifiedThreadNominalSize Nominal => UnifiedSize.Nominal;

    /// <summary>The exact number of threads per inch.</summary>
    public UnifiedThreadTpi Tpi => UnifiedSize.Tpi;

    /// <summary>Computes the basic diameters and external root radii in inches.</summary>
    public UnjThreadBasicDimensions GetBasicDimensions() => UnjThreadGeometry.GetBasicDimensions(Nominal.Inches, Tpi.Value);

    /// <summary>Gets the class diameter and radius limits in inches.</summary>
    public UnjThreadClassLimits GetClassLimits(UnjThreadClass toleranceClass, bool useSpecificationValues = true) =>
        UnjThreadGeometry.GetClassLimits(Nominal.Inches, Tpi.Value, UnifiedSize.Series, toleranceClass, useSpecificationValues);

    /// <summary>Builds a basic or class-modelled cutting groove in millimetres.</summary>
    public ThreadGroove GetGroove(ThreadSide side, UnjThreadClass? toleranceClass = null) =>
        UnjThreadGeometry.GetGroove(this, side, toleranceClass);

    /// <summary>Formats the nominal major diameter to the specification's four decimal places.</summary>
    public string FormatNominal() => Nominal.Inches.ToString("0.0000", CultureInfo.InvariantCulture);

    /// <summary>Formats a gauge size or fractional designation in either mixed-fraction spelling.</summary>
    public string FormatFractionalDesignation(bool hyphenated = false) => Nominal.TenThousandths == 0
        ? string.Empty
        : $"{Nominal.Format(hyphenated)}-{Tpi.Format(hyphenated)} {UnjThreadCatalogue.GetDesignationSymbol(Series)}";

    /// <summary>Formats the four-place designation, such as <c>0.2500-20 UNJC</c>.</summary>
    public override string ToString() => Nominal.TenThousandths == 0 ? string.Empty
        : FormattableString.Invariant($"{FormatNominal()}-{Tpi.Value:0.#} {UnjThreadCatalogue.GetDesignationSymbol(Series)}");
}

/// <summary>Looks up the six UNJ series in MIL-S-8879C.</summary>
public static class UnjThreadCatalogue
{
    private static readonly (string Name, string Symbol, string Table, UnifiedThreadSeries Unified)[] SeriesInfo =
    [
        ("UNJC", "UNJC", "II", UnifiedThreadSeries.Unc),
        ("UNJF", "UNJF", "III", UnifiedThreadSeries.Unf),
        ("UNJEF", "UNJEF", "IV", UnifiedThreadSeries.Unef),
        ("8UNJ", "UNJ", "V", UnifiedThreadSeries.Un8),
        ("12UNJ", "UNJ", "VI", UnifiedThreadSeries.Un12),
        ("16UNJ", "UNJ", "VII", UnifiedThreadSeries.Un16),
    ];

    private static readonly string[] DesignationSymbols = ["UNJEF", "UNJC", "UNJF", "UNJ"];
    private static readonly ImmutableArray<UnjThreadSeries> SeriesOrder = [.. Enum.GetValues<UnjThreadSeries>()];
    private static readonly ImmutableArray<UnjThreadSize>[] Members =
        SeriesOrder.Select(series => UnifiedThreadCatalogue.GetSizes(GetToleranceSeries(series))
            .Where(size => IsInRange(series, size.Nominal)).Select(size => new UnjThreadSize(series, size)).ToImmutableArray()).ToArray();

    /// <summary>Gets all six series in specification order.</summary>
    public static ImmutableArray<UnjThreadSeries> Series => SeriesOrder;

    /// <summary>Gets a published series name such as <c>UNJC</c> or <c>16UNJ</c>.</summary>
    public static string GetSeriesName(UnjThreadSeries series) => SeriesInfo[GetSeriesIndex(series)].Name;

    /// <summary>Gets the symbol used in a designation. The constant-pitch series share <c>UNJ</c>.</summary>
    public static string GetDesignationSymbol(UnjThreadSeries series) => SeriesInfo[GetSeriesIndex(series)].Symbol;

    /// <summary>Gets the MIL-S-8879C table that prints the series.</summary>
    public static string GetSpecificationTable(UnjThreadSeries series) => SeriesInfo[GetSeriesIndex(series)].Table;

    /// <summary>Gets the Unified series whose engagement and pitch diameter tolerance apply.</summary>
    public static UnifiedThreadSeries GetToleranceSeries(UnjThreadSeries series) => SeriesInfo[GetSeriesIndex(series)].Unified;

    /// <summary>Gets the listed sizes in increasing diameter order.</summary>
    public static ImmutableArray<UnjThreadSize> GetSizes(UnjThreadSeries series) => Members[GetSeriesIndex(series)];

    /// <summary>Parses a published series name, ignoring case and surrounding whitespace.</summary>
    public static bool TryParseSeries(string? name, out UnjThreadSeries series)
    {
        var normalized = name?.Trim();
        var index = normalized is not null && normalized.All(char.IsAscii)
            ? Array.FindIndex(SeriesInfo, candidate => string.Equals(normalized, candidate.Name, StringComparison.OrdinalIgnoreCase))
            : -1;
        series = index >= 0 ? (UnjThreadSeries)index : default;
        return index >= 0;
    }

    /// <summary>Looks up a member of a specified series by exact nominal size and thread count.</summary>
    public static bool TryFind(UnjThreadSeries series, UnifiedThreadNominalSize nominal, UnifiedThreadTpi tpi, out UnjThreadSize size)
    {
        size = default;
        if ((uint)series >= (uint)SeriesInfo.Length || !IsInRange(series, nominal) ||
            !UnifiedThreadCatalogue.TryFind(GetToleranceSeries(series), nominal, tpi, out var unified))
            return false;
        size = new(series, unified);
        return true;
    }

    /// <summary>Looks up the listed diameter within 0.00005 inch and with the exact thread count.</summary>
    public static bool TryFind(double majorDiameter, double threadsPerInch, out UnjThreadSize size)
    {
        size = default;
        if (!UnifiedThreadCatalogue.TryFind(majorDiameter, threadsPerInch, out var unified))
            return false;
        var index = Array.FindIndex(SeriesInfo, candidate => candidate.Unified == unified.Series);
        if (index < 0 || !IsInRange((UnjThreadSeries)index, unified.Nominal))
            return false;
        size = new((UnjThreadSeries)index, unified);
        return true;
    }

    /// <summary>Looks up a numeric diameter and thread count within the specified series.</summary>
    public static bool TryFind(UnjThreadSeries series, double majorDiameter, double threadsPerInch, out UnjThreadSize size)
    {
        if (TryFind(majorDiameter, threadsPerInch, out size) && size.Series == series)
            return true;
        size = default;
        return false;
    }

    /// <summary>Looks up a UNJ designation with a decimal, gauge or fractional major diameter.</summary>
    /// <remarks>Accepts whole or half threads per inch, with the series symbol directly after the thread count or separated by whitespace.</remarks>
    public static bool TryParseDesignation(string? designation, out UnjThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var normalized = string.Join(' ', designation.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries));
        if (!normalized.All(char.IsAscii))
            return false;
        var symbol = Array.Find(DesignationSymbols, ending => normalized.EndsWith(ending, StringComparison.OrdinalIgnoreCase));
        if (symbol is null)
            return false;

        var dimensions = normalized[..^symbol.Length].TrimEnd();
        for (var i = 1; i < dimensions.Length; i++)
        {
            if (dimensions[i] != '-' || !UnifiedThreadNominalSize.TryParse(dimensions[..i], out var nominal) ||
                !TryReadTpi(dimensions.AsSpan(i + 1), out var tpi))
                continue;
            foreach (var series in SeriesOrder)
            {
                if (GetDesignationSymbol(series) == symbol && TryFind(series, nominal, tpi, out size))
                    return true;
            }
        }
        return false;
    }

    private static bool TryReadTpi(ReadOnlySpan<char> text, out UnifiedThreadTpi tpi)
    {
        tpi = default;
        text = text.Trim();
        var fractionLength = text.EndsWith(" 1/2", StringComparison.Ordinal) || text.EndsWith("-1/2", StringComparison.Ordinal) ? 4
            : text.EndsWith(".5", StringComparison.Ordinal) ? 2 : 0;
        var suffixLength = fractionLength > 0 || !text.EndsWith(".0", StringComparison.Ordinal) ? fractionLength : 2;
        var wholeText = suffixLength > 0 ? text[..^suffixLength] : text;
        if (fractionLength > 0)
            wholeText = wholeText.Trim();
        if (wholeText.IsEmpty || wholeText[0] == '-' || wholeText.Contains('\0') ||
            !uint.TryParse(wholeText, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out var whole) ||
            whole > uint.MaxValue / 2 || (whole == 0 && fractionLength == 0))
            return false;
        tpi = new(whole * 2 + (fractionLength > 0 ? 1U : 0U));
        return true;
    }

    private static int GetSeriesIndex(UnjThreadSeries series) => (uint)series < (uint)SeriesInfo.Length
        ? (int)series
        : throw new ArgumentOutOfRangeException(nameof(series), series, "The UNJ thread series is unrecognized.");

    private static bool IsInRange(UnjThreadSeries series, UnifiedThreadNominalSize nominal) =>
        series != UnjThreadSeries.Unj8 || nominal.TenThousandths <= 40_000;
}
