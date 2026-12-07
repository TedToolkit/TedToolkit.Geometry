// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the nominal series and their membership rules in solidcore/src/threads/unified.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A series of 60-degree Unified inch threads.</summary>
public enum UnifiedThreadSeries
{
    /// <summary>Unified coarse, UNC.</summary>
    Unc,
    /// <summary>Unified fine, UNF.</summary>
    Unf,
    /// <summary>Unified extra fine, UNEF.</summary>
    Unef,
    /// <summary>Constant 4 threads per inch.</summary>
    Un4,
    /// <summary>Constant 6 threads per inch.</summary>
    Un6,
    /// <summary>Constant 8 threads per inch.</summary>
    Un8,
    /// <summary>Constant 12 threads per inch.</summary>
    Un12,
    /// <summary>Constant 16 threads per inch.</summary>
    Un16,
    /// <summary>Constant 20 threads per inch.</summary>
    Un20,
    /// <summary>Constant 28 threads per inch.</summary>
    Un28,
    /// <summary>Constant 32 threads per inch.</summary>
    Un32,
    /// <summary>Unified special, UNS.</summary>
    Uns,
}

/// <summary>Looks up the Unified inch-thread series and their published sizes.</summary>
public static class UnifiedThreadCatalogue
{
    private static readonly string[] SeriesNames = ["UNC", "UNF", "UNEF", "4UN", "6UN", "8UN", "12UN", "16UN", "20UN", "28UN", "32UN", "UNS"];

    private static readonly (uint Number, uint Halves)[] CoarseNumbers =
        [(1, 128), (2, 112), (3, 96), (4, 80), (5, 80), (6, 64), (8, 64), (10, 48), (12, 48)];

    private static readonly (uint Number, uint Halves)[] FineNumbers =
        [(0, 160), (1, 144), (2, 128), (3, 112), (4, 96), (5, 88), (6, 80), (8, 72), (10, 64), (12, 56)];

    private static readonly uint[] CoarseSizes =
        [4, 5, 6, 7, 8, 9, 10, 12, 14, 16, 18, 20, 22, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 64];

    private static readonly uint[] FineSizes = [4, 5, 6, 7, 8, 9, 10, 12, 14, 16, 18, 20, 22, 24];

    private static readonly (uint From, uint Halves)[] CoarseSteps =
        [(4, 40), (5, 36), (6, 32), (7, 28), (8, 26), (9, 24), (10, 22), (12, 20), (14, 18), (16, 16),
         (18, 14), (22, 12), (28, 10), (32, 9), (40, 8)];

    private static readonly (uint From, uint Halves)[] FineSteps =
        [(4, 56), (5, 48), (7, 40), (9, 36), (12, 32), (14, 28), (16, 24)];

    private static readonly (uint From, uint Halves)[] ExtraFineSteps = [(4, 64), (7, 56), (9, 48), (12, 40), (17, 36)];

    // The bounds are in ten-thousandths, including the numbered-size exceptions.
    private static readonly (ushort Count, uint From, uint To)[] ConstantPitchRanges =
    [
        (4, 25_000, 60_000), (6, 13_750, 60_000), (8, 10_000, 60_000), (12, 5_625, 60_000),
        (16, 3_750, 60_000), (20, 2_500, 30_000), (28, 2_160, 15_000), (32, 1_380, 10_000),
    ];

    private static readonly (ushort Count, uint From, uint To)[] SpecialRanges =
    [
        (56, 1_900, 2_500), (48, 1_900, 3_125), (40, 1_900, 10_000), (36, 1_900, 10_000), (28, 1_900, 15_000),
        (27, 2_500, 10_000), (24, 2_500, 16_250), (18, 3_750, 37_500), (14, 5_000, 60_000), (12, 5_000, 5_000),
        (10, 8_750, 60_000),
    ];

    private static readonly (uint Units, ushort Count)[] AdditionalSpecialSizes =
        [(3_900, 27), (20_625, 16), (21_875, 16), (23_125, 16), (24_375, 16)];

    private static readonly ImmutableArray<UnifiedThreadSeries> SeriesOrder = [.. Enum.GetValues<UnifiedThreadSeries>()];

    private static readonly ImmutableArray<(UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi)>[] TableSizes =
        BuildTableSizes();

    private static readonly ImmutableArray<UnifiedThreadSize>[] SeriesMembers = BuildSeriesMembers();

    private static readonly Dictionary<(UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi), UnifiedThreadSize> BySize =
        SeriesMembers.SelectMany(sizes => sizes).ToDictionary(size => (size.Nominal, size.Tpi));

    private static readonly Dictionary<string, UnifiedThreadSize> ByDesignation = BuildDesignationIndex();

    /// <summary>Gets all series in catalogue order.</summary>
    public static ImmutableArray<UnifiedThreadSeries> Series => SeriesOrder;

    /// <summary>Gets the series name, such as <c>UNC</c> or <c>16UN</c>.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The series is unrecognized.</exception>
    public static string GetSeriesName(UnifiedThreadSeries series) => SeriesNames[GetSeriesIndex(series)];

    /// <summary>Gets the symbol used in a designation. Constant-pitch series share the symbol <c>UN</c>.</summary>
    public static string GetDesignationSymbol(UnifiedThreadSeries series) =>
        GetConstantPitch(series).HasValue ? "UN" : GetSeriesName(series);

    /// <summary>Gets the fixed threads per inch for a constant-pitch series, if applicable.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The series is unrecognized.</exception>
    public static ushort? GetConstantPitch(UnifiedThreadSeries series)
    {
        var offset = GetSeriesIndex(series) - (int)UnifiedThreadSeries.Un4;
        return (uint)offset < (uint)ConstantPitchRanges.Length ? ConstantPitchRanges[offset].Count : null;
    }

    /// <summary>Parses a series name using case-insensitive matching and ignoring surrounding whitespace.</summary>
    public static bool TryParseSeries(string? name, out UnifiedThreadSeries series)
    {
        var trimmed = name?.Trim();
        var index = trimmed is not null && trimmed.All(char.IsAscii)
            ? Array.FindIndex(SeriesNames, candidate => string.Equals(trimmed, candidate, StringComparison.OrdinalIgnoreCase))
            : -1;
        series = index >= 0 ? (UnifiedThreadSeries)index : default;
        return index >= 0;
    }

    /// <summary>Gets the members of a series, ordered by increasing diameter and then increasing threads per inch.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The series is unrecognized.</exception>
    public static ImmutableArray<UnifiedThreadSize> GetSizes(UnifiedThreadSeries series) => SeriesMembers[GetSeriesIndex(series)];

    /// <summary>Gets the nominal dimensions shown in a series table.</summary>
    /// <remarks>A constant-pitch series table includes sizes classified under UNC, UNF or UNEF. UNS has a separate special-thread table and returns an empty array here.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The series is unrecognized.</exception>
    public static ImmutableArray<(UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi)> GetTableSizes(UnifiedThreadSeries series) =>
        TableSizes[GetSeriesIndex(series)];

    /// <summary>Looks up a member with the exact diameter, thread count and series.</summary>
    public static bool TryFind(UnifiedThreadSeries series, UnifiedThreadNominalSize nominal, UnifiedThreadTpi tpi, out UnifiedThreadSize size)
    {
        if (BySize.TryGetValue((nominal, tpi), out size) && size.Series == series)
            return true;
        size = default;
        return false;
    }

    /// <summary>Looks up a member whose diameter differs by less than 0.00005 inch and whose thread count matches exactly.</summary>
    public static bool TryFind(double majorDiameter, double threadsPerInch, out UnifiedThreadSize size)
    {
        size = default;
        if (!UnifiedThreadGeometry.IsSupportedDimension(majorDiameter) || !UnifiedThreadGeometry.IsSupportedDimension(threadsPerInch))
            return false;
        var nominal = new UnifiedThreadNominalSize((uint)Math.Round(majorDiameter * UnifiedThreadNominalSize.UnitsPerInch, MidpointRounding.AwayFromZero));
        var halves = threadsPerInch * 2;
        return Math.Abs(nominal.Inches - majorDiameter) < 0.00005 && halves == Math.Truncate(halves) &&
            BySize.TryGetValue((nominal, new((uint)halves)), out size);
    }

    /// <summary>Looks up a numeric diameter and thread count within one series.</summary>
    public static bool TryFind(UnifiedThreadSeries series, double majorDiameter, double threadsPerInch, out UnifiedThreadSize size)
    {
        if (TryFind(majorDiameter, threadsPerInch, out size) && size.Series == series)
            return true;
        size = default;
        return false;
    }

    /// <summary>Looks up a published designation, accepting the spaced and hyphenated spellings without regard to case.</summary>
    public static bool TryParseDesignation(string? designation, out UnifiedThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var normalized = string.Join(' ', designation.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries));
        return normalized.All(char.IsAscii) && ByDesignation.TryGetValue(normalized, out size);
    }

    private static int GetSeriesIndex(UnifiedThreadSeries series) =>
        (uint)series < (uint)SeriesNames.Length ? (int)series : throw new ArgumentOutOfRangeException(nameof(series), series, "The series is unrecognized.");

    private static ImmutableArray<(UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi)>[] BuildTableSizes()
    {
        var tables = new ImmutableArray<(UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi)>[SeriesNames.Length];
        tables[(int)UnifiedThreadSeries.Unc] = [.. BuildGraded(CoarseNumbers, CoarseSizes, CoarseSteps)];
        tables[(int)UnifiedThreadSeries.Unf] = [.. BuildGraded(FineNumbers, FineSizes, FineSteps)];
        tables[(int)UnifiedThreadSeries.Unef] = [.. BuildGraded([(12, 64)], Range(4, 27), ExtraFineSteps)];

        uint[] grid = [.. new uint[] { 6, 8, 10, 12 }.Select(UnifiedThreadNominalSize.GetNumberUnits),
            .. Range(4, 32).Concat(Range(34, 96, 2)).Select(value => value * UnifiedThreadNominalSize.UnitsPerSixteenth)];
        for (var i = 0; i < ConstantPitchRanges.Length; i++)
        {
            var (count, from, to) = ConstantPitchRanges[i];
            tables[(int)UnifiedThreadSeries.Un4 + i] =
                [.. grid.Where(units => units >= from && units <= to).Select(units => Pair(units, count))];
        }
        tables[(int)UnifiedThreadSeries.Uns] = [];
        return tables;
    }

    private static ImmutableArray<UnifiedThreadSize>[] BuildSeriesMembers()
    {
        var sizes = new ImmutableArray<UnifiedThreadSize>[SeriesNames.Length];
        var claimed = new HashSet<(UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi)>();
        foreach (var series in SeriesOrder)
        {
            var rows = series == UnifiedThreadSeries.Uns ? BuildSpecialSizes() : TableSizes[(int)series];
            // The graded series take precedence over constant-pitch series. UNS fills the remaining pairs.
            sizes[(int)series] = [.. rows.Where(claimed.Add)
                .OrderBy(row => row.Nominal.TenThousandths).ThenBy(row => row.Tpi.Halves)
                .Select(row => new UnifiedThreadSize(series, row.Nominal, row.Tpi))];
        }
        return sizes;
    }

    private static IEnumerable<(UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi)> BuildGraded(
        (uint Number, uint Halves)[] numbers, IEnumerable<uint> fractions, (uint From, uint Halves)[] steps)
    {
        foreach (var (number, halves) in numbers)
            yield return (UnifiedThreadNominalSize.FromNumber((int)number), new(halves));
        foreach (var fraction in fractions)
            yield return (UnifiedThreadNominalSize.FromSixteenths(fraction), new(steps.Last(step => fraction >= step.From).Halves));
    }

    private static IEnumerable<(UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi)> BuildSpecialSizes()
    {
        uint[] grid = [UnifiedThreadNominalSize.GetNumberUnits(10), UnifiedThreadNominalSize.GetNumberUnits(12),
            .. Range(4, 10).Concat(Range(12, 32, 2)).Concat(Range(36, 96, 4))
                .Select(value => value * UnifiedThreadNominalSize.UnitsPerSixteenth)];
        foreach (var (count, from, to) in SpecialRanges)
        foreach (var units in grid)
        {
            if (units >= from && units <= to)
                yield return Pair(units, count);
        }
        foreach (var (units, count) in AdditionalSpecialSizes)
            yield return Pair(units, count);
    }

    private static (UnifiedThreadNominalSize Nominal, UnifiedThreadTpi Tpi) Pair(uint units, ushort count) =>
        (new(units), UnifiedThreadTpi.FromWhole(count));

    private static IEnumerable<uint> Range(uint from, uint to, uint step = 1)
    {
        for (var value = from; value <= to; value += step)
            yield return value;
    }

    private static Dictionary<string, UnifiedThreadSize> BuildDesignationIndex()
    {
        var designations = new Dictionary<string, UnifiedThreadSize>(StringComparer.OrdinalIgnoreCase);
        foreach (var size in BySize.Values)
        {
            designations[size.FormatDesignation()] = size;
            designations[size.FormatDesignation(hyphenated: true)] = size;
        }
        return designations;
    }
}
