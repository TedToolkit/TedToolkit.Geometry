// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the H28 table X.2 hose coupling designations and services in solidcore/src/threads/hose.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>An exact nominal hose size in sixteenths of an inch.</summary>
/// <param name="Sixteenths">The nominal hose size, measured in sixteenths.</param>
public readonly record struct HoseNominalSize(uint Sixteenths)
{
    /// <summary>The nominal hose size in inches.</summary>
    public double Inches => Sixteenths / 16.0;

    /// <summary>Formats the nominal size as a reduced fraction or mixed number.</summary>
    public override string ToString() => new PipeNominalSize(Sixteenths).Format();

    /// <summary>Reads a whole, fractional or decimal size up to 4,096 inches in exact sixteenths.</summary>
    public static bool TryParse(string? value, out HoseNominalSize size) => TryParse(value.AsSpan(), out size);

    internal static bool TryParse(ReadOnlySpan<char> text, out HoseNominalSize size)
    {
        text = text.Trim();
        size = default;
        if (PipeNominalSize.TryParse(text, out var pipe))
        {
            size = new(pipe.Sixteenths);
            return true;
        }
        if (text.IsEmpty || text.Length > 12 || text.Contains('\0') || !decimal.TryParse(text, NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out var parsed))
            return false;
        var units = 16 * parsed;
        if (units is not (> 0 and <= 65536) || decimal.Truncate(units) != units)
            return false;
        size = new((uint)units);
        return true;
    }
}

/// <summary>The H28 hose coupling series.</summary>
public enum HoseThreadSeries
{
    /// <summary>A hose coupling intended to mate to standard pipe threads.</summary>
    Npsh,
    /// <summary>A garden, chemical engine, booster or fire hose coupling.</summary>
    Nh,
    /// <summary>The 4-inch special naval fire hose coupling.</summary>
    NhSpecial,
}

/// <summary>A hose connection service named in table X.2.</summary>
public enum HoseThreadService
{
    /// <summary>A garden hose connection.</summary>
    GardenHose,
    /// <summary>A chemical engine or booster hose connection.</summary>
    ChemicalEngineAndBoosterHose,
    /// <summary>A fire hose connection.</summary>
    FireHose,
    /// <summary>A hose connection to a standard pipe thread.</summary>
    PipeConnections,
}

/// <summary>A listed hose size, pitch and coupling series.</summary>
public readonly record struct HoseThreadSize
{
    internal HoseThreadSize(HoseThreadSeries series, HoseNominalSize hoseSize, uint threadsPerInchHalves)
    {
        Series = series;
        HoseSize = hoseSize;
        ThreadsPerInchHalves = threadsPerInchHalves;
    }

    /// <summary>The coupling series.</summary>
    public HoseThreadSeries Series { get; }
    /// <summary>The nominal size of the hose.</summary>
    public HoseNominalSize HoseSize { get; }
    /// <summary>Twice the threads-per-inch count.</summary>
    public uint ThreadsPerInchHalves { get; }
    /// <summary>The number of threads per inch.</summary>
    public double ThreadsPerInch => ThreadsPerInchHalves / 2.0;
    /// <summary>The matching nominal pipe size of an NPSH coupling, when applicable.</summary>
    public PipeNominalSize? PipeSize => Series == HoseThreadSeries.Npsh && HoseSize.Sixteenths > 0 ? new PipeNominalSize(HoseSize.Sixteenths) : null;
    /// <summary>The service associated with the hose coupling.</summary>
    public HoseThreadService Service => HoseThreadCatalogue.GetTableRow(this)?.Service ?? HoseThreadService.PipeConnections;
    /// <summary>Whether the handbook tables give an allowance and size limits for the nipple and coupling.</summary>
    public bool HasHandbookLimits => HoseThreadCatalogue.GetTableRow(this).HasValue;

    /// <summary>Gets the basic nipple and coupling dimensions in inches.</summary>
    public HoseThreadBasicDimensions GetBasicDimensions() => HoseThreadGeometry.GetBasicDimensions(this);

    /// <summary>Gets the handbook size limits of the nipple or coupling in inches.</summary>
    public HoseThreadClassLimits GetClassLimits(ThreadSide side) => HoseThreadGeometry.GetClassLimits(this, side);

    /// <summary>Gets the handbook tolerances and allowance in inches.</summary>
    public HoseThreadTolerances GetTolerances() => HoseThreadGeometry.GetTolerances(this);

    /// <summary>Formats the handbook's designation, such as <c>3/4-8NH</c>.</summary>
    public override string ToString() => HoseSize.Sixteenths == 0 ? string.Empty :
        $"{HoseSize}-{new UnifiedThreadTpi(ThreadsPerInchHalves).Format()}{HoseThreadCatalogue.GetSymbol(Series)}";
}

/// <summary>Looks up listed NH, NH(SPL) and NPSH hose coupling threads.</summary>
public static class HoseThreadCatalogue
{
    private static readonly TableRow[] Rows =
    [
        new(HoseThreadSeries.Nh, HoseThreadService.GardenHose, [8, 10, 12], 23, 10625, 100),
        new(HoseThreadSeries.Nh, HoseThreadService.ChemicalEngineAndBoosterHose, [12, 16], 16, 13750, 120),
        new(HoseThreadSeries.Nh, HoseThreadService.FireHose, [24], 18, 19900, 120),
        new(HoseThreadSeries.Npsh, HoseThreadService.PipeConnections, [8], 28, null, 75),
        new(HoseThreadSeries.Npsh, HoseThreadService.PipeConnections, [12], 28, null, 75),
        new(HoseThreadSeries.Npsh, HoseThreadService.PipeConnections, [16], 23, null, 100),
        new(HoseThreadSeries.Npsh, HoseThreadService.PipeConnections, [20], 23, null, 100),
        new(HoseThreadSeries.Npsh, HoseThreadService.PipeConnections, [24], 23, null, 100),
        new(HoseThreadSeries.Npsh, HoseThreadService.PipeConnections, [32], 23, null, 100),
        new(HoseThreadSeries.Nh, HoseThreadService.FireHose, [40], 15, 30686, 150),
        new(HoseThreadSeries.Nh, HoseThreadService.FireHose, [48], 12, 36239, 150),
        new(HoseThreadSeries.Nh, HoseThreadService.FireHose, [56], 12, 42439, 200),
        new(HoseThreadSeries.NhSpecial, HoseThreadService.FireHose, [64], 12, 49082, 201),
        new(HoseThreadSeries.Nh, HoseThreadService.FireHose, [64], 8, 50109, 250),
        new(HoseThreadSeries.Nh, HoseThreadService.FireHose, [72], 8, 57609, 250),
        new(HoseThreadSeries.Nh, HoseThreadService.FireHose, [80], 8, 62600, 250),
        new(HoseThreadSeries.Nh, HoseThreadService.FireHose, [96], 8, 70250, 250),
    ];

    private static readonly ImmutableArray<HoseThreadSize> Npsh = [.. AmericanPipeThreadCatalogue.GetSizes(AmericanPipeThreadSeries.Npt)
        .Where(thread => thread.NominalSize.Sixteenths is >= 8 and <= 64)
        .Select(thread => new HoseThreadSize(HoseThreadSeries.Npsh, new(thread.NominalSize.Sixteenths), thread.ThreadsPerInchHalves))];
    private static readonly ImmutableArray<HoseThreadSize> NhAndSpecial = [.. Rows.Where(row => row.Series != HoseThreadSeries.Npsh)
        .SelectMany(row => row.HoseSizes.Select(size => new HoseThreadSize(row.Series, new(size), row.ThreadsPerInchHalves)))];
    private static readonly ImmutableArray<HoseThreadSize> All = [.. Npsh, .. NhAndSpecial];
    private static readonly ImmutableArray<HoseThreadSize> Nh = [.. NhAndSpecial.Where(size => size.Series == HoseThreadSeries.Nh)];
    private static readonly ImmutableArray<HoseThreadSize> NhSpecial = [.. NhAndSpecial.Where(size => size.Series == HoseThreadSeries.NhSpecial)];
    private static readonly (string Name, HoseThreadSeries Series)[] Symbols =
    [ ("NH (SPL)", HoseThreadSeries.NhSpecial), ("NH(SPL)", HoseThreadSeries.NhSpecial), ("NPSH", HoseThreadSeries.Npsh), ("NST", HoseThreadSeries.Nh), ("NH", HoseThreadSeries.Nh) ];

    /// <summary>Gets the symbol used in H28 designations.</summary>
    public static string GetSymbol(HoseThreadSeries series) => series switch
    {
        HoseThreadSeries.Npsh => "NPSH", HoseThreadSeries.Nh => "NH", HoseThreadSeries.NhSpecial => "NH(SPL)",
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The hose thread series is unrecognized."),
    };

    /// <summary>Parses a series symbol, including NST as an NH synonym.</summary>
    public static bool TryParseSeries(string? designation, out HoseThreadSeries series)
    {
        var text = designation.AsSpan().Trim();
        foreach (var symbol in Symbols)
        {
            if (!text.Equals(symbol.Name, StringComparison.OrdinalIgnoreCase))
                continue;
            series = symbol.Series;
            return true;
        }
        series = default;
        return false;
    }

    /// <summary>Gets the series' list, ordered by size for NPSH or by the handbook table for NH.</summary>
    public static ImmutableArray<HoseThreadSize> GetSizes(HoseThreadSeries series) => series switch
    {
        HoseThreadSeries.Npsh => Npsh, HoseThreadSeries.Nh => Nh, HoseThreadSeries.NhSpecial => NhSpecial,
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The hose thread series is unrecognized."),
    };

    /// <summary>Finds a listed series, nominal size and exact pitch in half threads per inch.</summary>
    public static bool TryFind(HoseThreadSeries series, HoseNominalSize nominalSize, uint threadsPerInchHalves, out HoseThreadSize size)
    {
        size = default;
        if (series is < HoseThreadSeries.Npsh or > HoseThreadSeries.NhSpecial)
            return false;
        foreach (var candidate in GetSizes(series))
        {
            if (candidate.HoseSize != nominalSize || candidate.ThreadsPerInchHalves != threadsPerInchHalves)
                continue;
            size = candidate;
            return true;
        }
        return false;
    }

    /// <summary>Finds a catalogue thread by exact nominal hose size in inches and half-increment threads per inch.</summary>
    public static bool TryFind(double hoseInches, double threadsPerInch, out HoseThreadSize size)
    {
        size = default;
        if (hoseInches is not (> 0 and <= 4096) || threadsPerInch is not (> 0 and <= 1000))
            return false;
        var units = hoseInches * 16;
        var halves = threadsPerInch * 2;
        if (Math.Truncate(units) != units || Math.Truncate(halves) != halves)
            return false;
        foreach (var candidate in All)
        {
            if (candidate.HoseSize.Sixteenths != units || candidate.ThreadsPerInchHalves != halves)
                continue;
            size = candidate;
            return true;
        }
        return false;
    }

    /// <summary>Parses a listed hose designation, allowing a decimal size and an invariant fractional pitch.</summary>
    public static bool TryParseDesignation(string? value, out HoseThreadSize size)
    {
        size = default;
        var text = value.AsSpan().Trim();
        if (text.Length is 0 or > 64)
            return false;
        foreach (var symbol in Symbols)
        {
            if (!text.EndsWith(symbol.Name, StringComparison.OrdinalIgnoreCase))
                continue;
            var head = text[..^symbol.Name.Length].Trim();
            for (var i = 0; i < head.Length; i++)
            {
                if (head[i] != '-' || !HoseNominalSize.TryParse(head[..i].TrimEnd('-'), out var nominal) ||
                    !TryParsePitch(head[i..].TrimStart('-').Trim(), out var pitch))
                    continue;
                if (TryFind(symbol.Series, nominal, pitch, out size))
                    return true;
            }
            return false;
        }
        return false;
    }

    internal static TableRow? GetTableRow(HoseThreadSize size)
    {
        foreach (var row in Rows)
        {
            if (row.Series == size.Series && row.ThreadsPerInchHalves == size.ThreadsPerInchHalves && row.HoseSizes.Contains(size.HoseSize.Sixteenths))
                return row;
        }
        return null;
    }

    private static bool TryParsePitch(ReadOnlySpan<char> text, out uint halves)
    {
        halves = 0;
        if (text.IsEmpty || text.Length > 12 || text.Contains('\0'))
            return false;
        var slash = text.IndexOf('/');
        if (slash < 0)
        {
            if (!decimal.TryParse(text, NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out var number))
                return false;
            var count = number * 2;
            if (count is not (> 0 and <= 2000) || decimal.Truncate(count) != count)
                return false;
            halves = (uint)count;
            return true;
        }
        var separator = text[..slash].IndexOfAny(' ', '-');
        ushort whole = 0;
        if ((separator >= 0 && !ThreadCatalogueParsing.TryReadDigits(text[..separator], 6, out whole)) ||
            !uint.TryParse(text[(separator + 1)..slash].Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out var numerator) ||
            !uint.TryParse(text[(slash + 1)..].Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out var denominator) || denominator == 0)
            return false;
        var doubled = (ulong)numerator * 2;
        var sum = (ulong)whole * 2 + doubled / denominator;
        if (doubled % denominator != 0 || sum is 0 or > 2000)
            return false;
        halves = (uint)sum;
        return true;
    }

    internal readonly record struct TableRow(HoseThreadSeries Series, HoseThreadService Service, uint[] HoseSizes, uint ThreadsPerInchHalves,
        int? NippleMajorTenThousandths, int AllowanceTenThousandths);
}
