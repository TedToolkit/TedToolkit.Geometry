// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the DIN 405 catalogue and basic form in solidcore/src/threads/knuckle.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>The evidence basis for catalogue sizes or dimensions.</summary>
public enum ThreadCatalogueBasis
{
    /// <summary>The reference derives its rule from published numerical data.</summary>
    InferredFromPublishedNumbers,
    /// <summary>The reference uses a supplied list of sizes.</summary>
    SuppliedSizeList,
}

/// <summary>The evidence basis for a family of thread sizes and basic dimensions.</summary>
/// <param name="Sizes">The basis of the listed size selection.</param>
/// <param name="Dimensions">The basis of the dimensions.</param>
/// <param name="Sources">The reference's description of its sources.</param>
public readonly record struct ThreadCatalogueStanding(ThreadCatalogueBasis Sizes, ThreadCatalogueBasis Dimensions, string Sources);

/// <summary>The two knuckle series distinguished by the source chart.</summary>
public enum KnuckleThreadSeries
{
    /// <summary>The first-choice series.</summary>
    One = 1,
    /// <summary>The series the chart advises against using in new designs.</summary>
    Two = 2,
}

/// <summary>A diameter range in a knuckle series. When supplied, the last digits restrict the stepped diameters.</summary>
/// <param name="FirstDiameter">The first diameter in millimetres.</param>
/// <param name="LastDiameter">The greatest possible diameter in millimetres.</param>
/// <param name="Step">The spacing in millimetres between candidate diameters.</param>
/// <param name="LastDigits">The accepted final digits, or no restrictions when empty.</param>
public readonly record struct KnuckleDiameterRun(ushort FirstDiameter, ushort LastDiameter, ushort Step, ImmutableArray<byte> LastDigits = default)
{
    /// <summary>Whether the exact diameter in whole millimetres is on this run.</summary>
    public bool Contains(ushort diameter) => Step > 0 && diameter >= FirstDiameter && diameter <= LastDiameter &&
        (diameter - FirstDiameter) % Step == 0 && (LastDigits.IsDefaultOrEmpty || LastDigits.Contains((byte)(diameter % 10)));
}

/// <summary>Basic knuckle-thread dimensions in millimetres.</summary>
/// <param name="MajorDiameter">The external crest diameter.</param>
/// <param name="Pitch">The exact axial pitch.</param>
/// <param name="ThreadsPerInch">The whole threads-per-inch count.</param>
/// <param name="PitchDiameter">The shared pitch diameter.</param>
/// <param name="ExternalMinorDiameter">The external root diameter.</param>
/// <param name="InternalMinorDiameter">The internal crest diameter.</param>
/// <param name="InternalMajorDiameter">The internal root diameter.</param>
public readonly record struct KnuckleThreadBasicDimensions(double MajorDiameter, double Pitch, byte ThreadsPerInch, double PitchDiameter,
    double ExternalMinorDiameter, double InternalMinorDiameter, double InternalMajorDiameter)
{
    /// <summary>The source standing of the inferred basic dimensions.</summary>
    public ThreadCatalogueStanding Standing => KnuckleThreadCatalogue.Standing;
}

/// <summary>A size from the knuckle thread family's inferred list. The family offers no tolerance classes.</summary>
public readonly record struct KnuckleThreadSize
{
    internal KnuckleThreadSize(ushort diameterMillimetres, KnuckleThreadSeries series, byte threadsPerInch)
    {
        DiameterMillimetres = diameterMillimetres;
        Series = series;
        ThreadsPerInch = threadsPerInch;
    }

    /// <summary>The nominal diameter in whole millimetres.</summary>
    public ushort DiameterMillimetres { get; }
    /// <summary>The source series.</summary>
    public KnuckleThreadSeries Series { get; }
    /// <summary>The threads-per-inch count for the diameter band.</summary>
    public byte ThreadsPerInch { get; }
    /// <summary>The axial pitch in millimetres.</summary>
    public double PitchMillimetres => 25.4 / ThreadsPerInch;
    /// <summary>Whether the upstream aggregate catalogue publishes this size.</summary>
    public bool IsInAggregateCatalogue => DiameterMillimetres != 0 && DiameterMillimetres is not (14 or 135);
    /// <summary>The source standing of the size and inferred basic dimensions.</summary>
    public ThreadCatalogueStanding Standing => KnuckleThreadCatalogue.Standing;

    /// <summary>Gets the basic dimensions in millimetres.</summary>
    public KnuckleThreadBasicDimensions GetBasicDimensions() => KnuckleThreadCatalogue.GetBasicDimensions(DiameterMillimetres, ThreadsPerInch);

    /// <summary>Gets the aggregate catalogue's fallback drill, rounded to 0.001 mm, when it publishes the size.</summary>
    public bool TryGetDefaultTapDrill(out double diameterMillimetres)
    {
        diameterMillimetres = default;
        if (!IsInAggregateCatalogue)
            return false;
        var minor = GetBasicDimensions().InternalMinorDiameter;
        diameterMillimetres = Math.Round(minor * 1000, MidpointRounding.AwayFromZero) / 1000;
        return true;
    }

    /// <summary>Formats a designation such as <c>Rd 40 x 1/6</c>.</summary>
    public override string ToString() => DiameterMillimetres == 0 ? string.Empty : FormattableString.Invariant($"Rd {DiameterMillimetres} x 1/{ThreadsPerInch}");
}

/// <summary>Queries the two knuckle series and evaluates their inferred basic radial dimensions.</summary>
public static class KnuckleThreadCatalogue
{
    /// <summary>The included flank angle in degrees.</summary>
    public const double IncludedAngleDegrees = 30;

    /// <summary>The source standing of the sizes and dimensions.</summary>
    public static ThreadCatalogueStanding Standing { get; } = new(ThreadCatalogueBasis.InferredFromPublishedNumbers, ThreadCatalogueBasis.InferredFromPublishedNumbers,
        "one gauge maker's chart (ring-plug-thread-gages.com); DIN 405 itself was not read");

    private static readonly ImmutableArray<KnuckleDiameterRun> FirstRuns = [new(8, 12, 1), new(14, 32, 2), new(36, 52, 4), new(55, 100, 5), new(110, 200, 10)];
    private static readonly ImmutableArray<KnuckleDiameterRun> SecondRuns = [new(34, 50, 4), new(56, 99, 1, [2, 8]), new(105, 195, 10)];
    private static readonly ImmutableArray<KnuckleThreadSize> Sizes = BuildSizes();
    private static readonly ImmutableArray<KnuckleThreadSize> FirstSizes = [.. Sizes.Where(size => size.Series == KnuckleThreadSeries.One)];
    private static readonly ImmutableArray<KnuckleThreadSize> SecondSizes = [.. Sizes.Where(size => size.Series == KnuckleThreadSeries.Two)];
    private static readonly ImmutableArray<KnuckleThreadSize> AggregateSizes = [.. Sizes.Where(size => size.IsInAggregateCatalogue)];
    private static readonly Dictionary<ushort, KnuckleThreadSize> ByDiameter = Sizes.ToDictionary(size => size.DiameterMillimetres);

    /// <summary>Gets the diameter rules for a single series.</summary>
    public static ImmutableArray<KnuckleDiameterRun> GetRuns(KnuckleThreadSeries series) => series switch
    {
        KnuckleThreadSeries.One => FirstRuns,
        KnuckleThreadSeries.Two => SecondRuns,
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The knuckle series is unrecognized."),
    };

    /// <summary>Gets all family sizes in increasing diameter order.</summary>
    public static ImmutableArray<KnuckleThreadSize> GetSizes() => Sizes;

    /// <summary>Gets the family sizes of a single series in increasing diameter order.</summary>
    public static ImmutableArray<KnuckleThreadSize> GetSizes(KnuckleThreadSeries series) => series switch
    {
        KnuckleThreadSeries.One => FirstSizes,
        KnuckleThreadSeries.Two => SecondSizes,
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The knuckle series is unrecognized."),
    };

    /// <summary>Gets the list published by the upstream aggregate thread catalogue.</summary>
    public static ImmutableArray<KnuckleThreadSize> GetAggregateCatalogueSizes() => AggregateSizes;

    /// <summary>Parses a series number with an optional <c>series</c> prefix, ignoring case and spaces.</summary>
    public static bool TryParseSeries(string? value, out KnuckleThreadSeries series)
    {
        var text = ThreadCatalogueParsing.Compact(value).AsSpan();
        if (text.StartsWith("series", StringComparison.OrdinalIgnoreCase))
            text = text[6..];
        series = text switch { "1" => KnuckleThreadSeries.One, "2" => KnuckleThreadSeries.Two, _ => default };
        return series != default;
    }

    /// <summary>Gets the band's pitch at a whole-millimetre diameter, including diameters between catalogue sizes.</summary>
    public static byte? GetBandThreadsPerInch(ushort diameterMillimetres) => diameterMillimetres switch
    {
        >= 105 => 4, >= 40 => 6, >= 14 => 8, >= 8 => 10, _ => null,
    };

    /// <summary>Finds a size by its whole-millimetre diameter.</summary>
    public static bool TryFind(ushort diameterMillimetres, out KnuckleThreadSize size) => ByDiameter.TryGetValue(diameterMillimetres, out size);

    /// <summary>Finds a size within 0.000000001 of the listed diameter in millimetres and its threads-per-inch count.</summary>
    public static bool TryFind(double diameterMillimetres, double threadsPerInch, out KnuckleThreadSize size)
    {
        size = default;
        if (diameterMillimetres is not (> 0 and <= 1000) || threadsPerInch is not (> 0 and <= 1000))
            return false;
        var whole = Math.Round(diameterMillimetres, MidpointRounding.AwayFromZero);
        if (Math.Abs(diameterMillimetres - whole) > 1e-9 || !TryFind((ushort)whole, out var candidate) || Math.Abs(candidate.ThreadsPerInch - threadsPerInch) > 1e-9)
            return false;
        size = candidate;
        return true;
    }

    /// <summary>Finds an <c>Rd</c> designation with an optional reciprocal pitch, ignoring case and spaces.</summary>
    public static bool TryParseDesignation(string? value, out KnuckleThreadSize size)
    {
        size = default;
        var text = ThreadCatalogueParsing.Compact(value).AsSpan();
        if (!text.StartsWith("rd", StringComparison.OrdinalIgnoreCase))
            return false;
        text = text[2..];
        var separator = text.IndexOfAny('x', 'X', '×');
        var diameter = separator < 0 ? text : text[..separator];
        if (!ThreadCatalogueParsing.TryReadDigits(diameter, 3, out var d) || !TryFind(d, out var candidate))
            return false;
        if (separator >= 0)
        {
            var pitch = text[(separator + 1)..];
            if (!pitch.StartsWith("1/", StringComparison.Ordinal) || !ThreadCatalogueParsing.TryReadDigits(pitch[2..], 3, out var n) || n != candidate.ThreadsPerInch)
                return false;
        }
        size = candidate;
        return true;
    }

    /// <summary>Computes the dimensions of an <c>Rd</c> thread up to 1,000 mm from its exact axial pitch.</summary>
    /// <exception cref="ArgumentException">The pitch leaves a nonpositive external root diameter.</exception>
    public static KnuckleThreadBasicDimensions GetBasicDimensions(double diameterMillimetres, byte threadsPerInch)
    {
        if (diameterMillimetres is not (> 0 and <= 1000))
            throw new ArgumentOutOfRangeException(nameof(diameterMillimetres), "The diameter must be positive and at most 1,000 mm.");
        if (threadsPerInch == 0)
            throw new ArgumentOutOfRangeException(nameof(threadsPerInch), "The threads-per-inch count must be positive.");
        var pitch = 25.4 / threadsPerInch;
        var root = diameterMillimetres - pitch;
        if (root <= 0)
            throw new ArgumentException("The pitch leaves a nonpositive external root diameter.", nameof(threadsPerInch));
        return new(diameterMillimetres, pitch, threadsPerInch, diameterMillimetres - .5 * pitch, root,
            diameterMillimetres - .9 * pitch, diameterMillimetres + .1 * pitch);
    }

    private static ImmutableArray<KnuckleThreadSize> BuildSizes()
    {
        var sizes = ImmutableArray.CreateBuilder<KnuckleThreadSize>();
        for (ushort d = 8; d <= 200; d++)
        {
            var pitch = GetBandThreadsPerInch(d)!.Value;
            if (FirstRuns.Any(run => run.Contains(d)))
                sizes.Add(new(d, KnuckleThreadSeries.One, pitch));
            else if (SecondRuns.Any(run => run.Contains(d)))
                sizes.Add(new(d, KnuckleThreadSeries.Two, pitch));
        }
        return sizes.ToImmutable();
    }
}

internal static class ThreadCatalogueParsing
{
    internal static string Compact(string? value) => value is null ? string.Empty : string.Concat(value.Where(c => !char.IsWhiteSpace(c)));

    internal static bool TryReadDigits(ReadOnlySpan<char> text, int maxCharacters, out ushort number)
    {
        number = 0;
        if (text.IsEmpty || text.Length > maxCharacters)
            return false;
        foreach (var character in text)
        {
            if (!char.IsAsciiDigit(character))
                return false;
        }
        return ushort.TryParse(text, NumberStyles.None, CultureInfo.InvariantCulture, out number);
    }
}
