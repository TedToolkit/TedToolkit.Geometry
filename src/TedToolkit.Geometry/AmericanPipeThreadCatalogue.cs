// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the H28 American tapered pipe sizes and names in solidcore/src/threads/pipe.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>The H28 American pipe thread series.</summary>
public enum AmericanPipeThreadSeries
{
    /// <summary>The American National general-purpose taper pipe thread.</summary>
    Npt,
    /// <summary>The American National dryseal taper pipe thread.</summary>
    Nptf,
    /// <summary>The mechanical joint parallel thread.</summary>
    Npsm,
    /// <summary>The locknut parallel thread.</summary>
    Npsl,
    /// <summary>The internal coupling parallel thread.</summary>
    Npsc,
    /// <summary>The dryseal internal fuel parallel thread.</summary>
    Npsf,
    /// <summary>The dryseal internal intermediate parallel thread.</summary>
    Npsi,
}

/// <summary>A listed H28 American pipe size.</summary>
public readonly record struct AmericanPipeThreadSize
{
    internal AmericanPipeThreadSize(AmericanPipeThreadSeries series, PipeNominalSize nominalSize)
    {
        Series = series;
        NominalSize = nominalSize;
    }

    /// <summary>The pipe thread series.</summary>
    public AmericanPipeThreadSeries Series { get; }
    /// <summary>The nominal pipe size used in the designation.</summary>
    public PipeNominalSize NominalSize { get; }
    /// <summary>Twice the threads-per-inch count.</summary>
    public uint ThreadsPerInchHalves => AmericanPipeThreadCatalogue.GetThreadsPerInchHalves(NominalSize);
    /// <summary>The threads-per-inch count.</summary>
    public double ThreadsPerInch => ThreadsPerInchHalves / 2.0;
    /// <summary>Whether the size has a taper gauge condition.</summary>
    public bool IsTapered => Series is AmericanPipeThreadSeries.Npt or AmericanPipeThreadSeries.Nptf;
    /// <summary>Whether the aggregate catalogue offers cutting geometry for this size.</summary>
    public bool IsInAggregateCatalogue => NominalSize.Sixteenths != 0 && Series is AmericanPipeThreadSeries.Npt or AmericanPipeThreadSeries.Nptf or
        AmericanPipeThreadSeries.Npsm or AmericanPipeThreadSeries.Npsl;
    /// <summary>Gets the handbook classes or gauge conditions of this size.</summary>
    public ImmutableArray<AmericanPipeThreadClass> AvailableClasses => AmericanPipeThreadCatalogue.GetClasses(Series);

    /// <summary>Gets the shared NPT basic dimensions in inches.</summary>
    public AmericanPipeThreadBasicDimensions GetBasicDimensions() => AmericanPipeThreadGeometry.GetNptBasicDimensions(NominalSize);

    /// <summary>Gets the H28 gauge condition and form limits for the supplied side.</summary>
    public AmericanPipeThreadGauge GetGauge(ThreadSide side) => AmericanPipeThreadGeometry.GetGauge(this, side);

    /// <summary>Gets the H28 limits of size for a listed parallel-thread class in inches.</summary>
    public AmericanPipeThreadClassLimits GetClassLimits(AmericanPipeThreadClass toleranceClass) => AmericanPipeThreadGeometry.GetClassLimits(this, toleranceClass);

    /// <summary>Creates the aggregate catalogue cutter in millimetres, using H28 hand-tight dimensions.</summary>
    /// <exception cref="KeyNotFoundException">The series supplies size limits but has no aggregate catalogue cutter.</exception>
    public ThreadGroove GetGroove(ThreadSide side) => AmericanPipeThreadGeometry.GetGroove(this, side);

    /// <summary>Creates the aggregate catalogue's class-modelled parallel cutter in millimetres.</summary>
    /// <exception cref="KeyNotFoundException">The series supplies size limits but has no aggregate catalogue cutter.</exception>
    public ThreadGroove GetGroove(ThreadSide side, AmericanPipeThreadClass toleranceClass) => AmericanPipeThreadGeometry.GetGroove(this, side, toleranceClass);

    /// <summary>Formats a designation such as <c>1/2-14 NPT</c> or <c>1-1/4-11 1/2 NPTF</c>.</summary>
    public override string ToString() => NominalSize.Sixteenths == 0 ? string.Empty :
        $"{NominalSize.Format(hyphenated: true)}-{new UnifiedThreadTpi(ThreadsPerInchHalves).Format()} {AmericanPipeThreadCatalogue.GetSymbol(Series)}";
}

/// <summary>Looks up the sizes of the H28 taper and parallel pipe series.</summary>
public static class AmericanPipeThreadCatalogue
{
    private static readonly (uint Sixteenths, int Outside, int HandTight)[] BasicRows =
    [
        (1, 3125, 1600), (2, 4050, 1615), (4, 5400, 2278), (6, 6750, 2400), (8, 8400, 3200), (12, 10500, 3390),
        (16, 13150, 4000), (20, 16600, 4200), (24, 19000, 4200), (32, 23750, 4360), (40, 28750, 6820), (48, 35000, 7660),
        (56, 40000, 8210), (64, 45000, 8440), (80, 55630, 9370), (96, 66250, 9580), (128, 86250, 10630), (160, 107500, 12100),
        (192, 127500, 13600), (224, 140000, 15620), (256, 160000, 18120), (288, 180000, 20000), (320, 200000, 21250), (384, 240000, 23750),
    ];

    private static readonly (uint Minimum, uint Maximum)[] Ranges = [(1, 384), (1, 48), (2, 96), (2, 192), (2, 64), (1, 16), (1, 16)];
    private static readonly ImmutableArray<ImmutableArray<AmericanPipeThreadSize>> Listed = [.. Enum.GetValues<AmericanPipeThreadSeries>().Select(BuildSizes)];
    private static readonly ImmutableArray<AmericanPipeThreadClass> GeneralClasses = [AmericanPipeThreadClass.External, AmericanPipeThreadClass.Internal];
    private static readonly ImmutableArray<AmericanPipeThreadClass> MechanicalClasses = [AmericanPipeThreadClass.A2, AmericanPipeThreadClass.B2];
    private static readonly ImmutableArray<AmericanPipeThreadClass> InternalClasses = [AmericanPipeThreadClass.Internal];
    private static readonly Dictionary<string, AmericanPipeThreadSize> Designations = BuildDesignationLookup();

    /// <summary>Gets the exact series symbol used in a designation.</summary>
    public static string GetSymbol(AmericanPipeThreadSeries series) => series switch
    {
        AmericanPipeThreadSeries.Npt => "NPT", AmericanPipeThreadSeries.Nptf => "NPTF", AmericanPipeThreadSeries.Npsm => "NPSM",
        AmericanPipeThreadSeries.Npsl => "NPSL", AmericanPipeThreadSeries.Npsc => "NPSC", AmericanPipeThreadSeries.Npsf => "NPSF",
        AmericanPipeThreadSeries.Npsi => "NPSI",
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The American pipe series is unrecognized."),
    };

    /// <summary>Gets the series' sizes in increasing nominal-size order.</summary>
    public static ImmutableArray<AmericanPipeThreadSize> GetSizes(AmericanPipeThreadSeries series) => (uint)series < Listed.Length
        ? Listed[(int)series] : throw new ArgumentOutOfRangeException(nameof(series), series, "The American pipe series is unrecognized.");

    /// <summary>Gets the classes or gauge conditions associated with the series.</summary>
    public static ImmutableArray<AmericanPipeThreadClass> GetClasses(AmericanPipeThreadSeries series) => series switch
    {
        AmericanPipeThreadSeries.Npt or AmericanPipeThreadSeries.Nptf or AmericanPipeThreadSeries.Npsl => GeneralClasses,
        AmericanPipeThreadSeries.Npsm => MechanicalClasses,
        AmericanPipeThreadSeries.Npsc or AmericanPipeThreadSeries.Npsf or AmericanPipeThreadSeries.Npsi => InternalClasses,
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The American pipe series is unrecognized."),
    };

    /// <summary>Finds a listed size by exact series and nominal pipe size.</summary>
    public static bool TryFind(AmericanPipeThreadSeries series, PipeNominalSize nominalSize, out AmericanPipeThreadSize size)
    {
        size = default;
        if ((uint)series >= Ranges.Length || !IsInRange(series, nominalSize.Sixteenths) || !TryGetInputs(nominalSize, out _, out _))
            return false;
        size = new(series, nominalSize);
        return true;
    }

    /// <summary>Parses a handbook pipe designation, with an optional pitch or the dryseal prefix where applicable.</summary>
    public static bool TryParseDesignation(string? designation, out AmericanPipeThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var text = string.Join(' ', designation.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries));
        return text.Length is > 0 and <= 40 && Designations.TryGetValue(text, out size);
    }

    internal static bool TryGetInputs(PipeNominalSize size, out int outside, out int handTight)
    {
        foreach (var row in BasicRows)
        {
            if (row.Sixteenths != size.Sixteenths)
                continue;
            (outside, handTight) = (row.Outside, row.HandTight);
            return true;
        }
        outside = 0;
        handTight = 0;
        return false;
    }

    internal static uint GetThreadsPerInchHalves(PipeNominalSize nominalSize) => nominalSize.Sixteenths switch
    {
        >= 40 => 16, >= 16 => 23, >= 8 => 28, >= 4 => 36, _ => 54,
    };

    private static ImmutableArray<AmericanPipeThreadSize> BuildSizes(AmericanPipeThreadSeries series) =>
        [.. BasicRows.Where(row => IsInRange(series, row.Sixteenths)).Select(row => new AmericanPipeThreadSize(series, new(row.Sixteenths)))];

    private static bool IsInRange(AmericanPipeThreadSeries series, uint size)
    {
        var (minimum, maximum) = Ranges[(int)series];
        return size >= minimum && size <= maximum;
    }

    private static Dictionary<string, AmericanPipeThreadSize> BuildDesignationLookup()
    {
        var result = new Dictionary<string, AmericanPipeThreadSize>(StringComparer.Ordinal);
        foreach (var threads in Listed)
        foreach (var thread in threads)
        {
            var symbol = GetSymbol(thread.Series);
            var dryseal = thread.Series is AmericanPipeThreadSeries.Nptf or AmericanPipeThreadSeries.Npsf or AmericanPipeThreadSeries.Npsi;
            var whole = (thread.ThreadsPerInchHalves / 2).ToString(CultureInfo.InvariantCulture);
            string[] pitches = thread.ThreadsPerInchHalves % 2 == 0 ? [whole] : [whole + " 1/2", whole + "-1/2", whole + ".5"];
            foreach (var size in new[] { thread.NominalSize.Format(), thread.NominalSize.Format(hyphenated: true) })
            {
                result[$"{size} {symbol}"] = thread;
                if (dryseal)
                    result[$"{size} DRYSEAL {symbol}"] = thread;
                foreach (var pitch in pitches)
                {
                    result[$"{size}-{pitch} {symbol}"] = thread;
                    result[$"{size}-{pitch}{symbol}"] = thread;
                    if (dryseal)
                        result[$"{size}-{pitch} DRYSEAL {symbol}"] = thread;
                }
            }
        }
        return result;
    }
}
