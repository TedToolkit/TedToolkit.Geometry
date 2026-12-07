// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the size representation and ISO catalogue in solidcore/src/threads/pipe.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A nominal pipe size in exact sixteenths of an inch.</summary>
/// <remarks>The size is the pipe designation. The basic thread geometry supplies the actual diameters.</remarks>
/// <param name="Sixteenths">The exact nominal size in sixteenths of an inch.</param>
public readonly record struct PipeNominalSize(uint Sixteenths)
{
    /// <summary>The nominal size in inches.</summary>
    public double Inches => Sixteenths / 16.0;

    /// <summary>Formats the size as a whole inch, a reduced fraction or a mixed number.</summary>
    public string Format(bool hyphenated = false)
    {
        var (whole, numerator) = uint.DivRem(Sixteenths, 16);
        if (numerator == 0)
            return whole.ToString(CultureInfo.InvariantCulture);
        uint denominator = 16;
        while (numerator % 2 == 0)
        {
            numerator /= 2;
            denominator /= 2;
        }
        var fraction = FormattableString.Invariant($"{numerator}/{denominator}");
        return whole == 0 ? fraction : FormattableString.Invariant($"{whole}{(hyphenated ? "-" : " ")}{fraction}");
    }

    /// <summary>Formats the nominal size, with a space before a fractional part.</summary>
    public override string ToString() => Format();

    /// <summary>Parses an invariant nominal size up to 4,096 inches. Fractions must be in lowest terms.</summary>
    public static bool TryParse(string? value, out PipeNominalSize size) => TryParse(value.AsSpan().Trim(), out size);

    internal static bool TryParse(ReadOnlySpan<char> text, out PipeNominalSize size)
    {
        size = default;
        var separator = text.IndexOfAny(' ', '-');
        var fraction = separator < 0 ? text : text[(separator + 1)..];
        var slash = fraction.IndexOf('/');
        if (slash < 0)
        {
            if (separator >= 0 || !ThreadCatalogueParsing.TryReadDigits(text, 6, out var whole) || whole is 0 or > 4096)
                return false;
            size = new((uint)whole * 16);
            return true;
        }
        ushort inches = 0;
        if ((separator >= 0 && !ThreadCatalogueParsing.TryReadDigits(text[..separator], 6, out inches)) || inches >= 4096 ||
            !ThreadCatalogueParsing.TryReadDigits(fraction[..slash], 6, out var numerator) ||
            !ThreadCatalogueParsing.TryReadDigits(fraction[(slash + 1)..], 6, out var denominator) ||
            numerator == 0 || numerator >= denominator || 16 % denominator != 0 || numerator % 2 == 0)
            return false;
        size = new((uint)(inches * 16 + numerator * (16 / denominator)));
        return true;
    }
}

/// <summary>The ISO pipe thread series.</summary>
public enum IsoPipeThreadSeries
{
    /// <summary>ISO 228-1 parallel pipe threads.</summary>
    G,
    /// <summary>ISO 7-1 external tapered pipe threads.</summary>
    R,
    /// <summary>ISO 7-1 internal tapered pipe threads.</summary>
    Rc,
    /// <summary>ISO 7-1 internal parallel pipe threads.</summary>
    Rp,
}

/// <summary>An ISO pipe thread size and its series.</summary>
public readonly record struct IsoPipeThreadSize
{
    internal IsoPipeThreadSize(IsoPipeThreadSeries series, PipeNominalSize nominalSize)
    {
        Series = series;
        NominalSize = nominalSize;
    }

    /// <summary>The series of the size.</summary>
    public IsoPipeThreadSeries Series { get; }
    /// <summary>The exact nominal designation size.</summary>
    public PipeNominalSize NominalSize { get; }
    /// <summary>The whole threads-per-inch count for this size.</summary>
    public int ThreadsPerInch => IsoPipeThreadCatalogue.GetThreadsPerInch(NominalSize);
    /// <summary>Whether the thread is tapered.</summary>
    public bool IsTapered => Series is IsoPipeThreadSeries.R or IsoPipeThreadSeries.Rc;

    /// <summary>Gets the classes of the series, including the one-sided gauge condition for tapered threads.</summary>
    public ImmutableArray<IsoPipeThreadClass> AvailableClasses => IsoPipeThreadCatalogue.GetClasses(Series);

    /// <summary>Gets the basic profile dimensions in millimetres, at the gauge plane for tapered threads.</summary>
    public IsoPipeThreadBasicDimensions GetBasicDimensions() => IsoPipeThreadGeometry.GetBasicDimensions(NominalSize);

    /// <summary>Gets the ISO 228-1 or ISO 7-1 parallel-thread class limits.</summary>
    public IsoPipeThreadClassLimits GetClassLimits(IsoPipeThreadClass toleranceClass) => IsoPipeThreadGeometry.GetClassLimits(this, toleranceClass);

    /// <summary>Gets the ISO 7-1 gauge condition for an R or Rc thread.</summary>
    public IsoPipeThreadGauge GetGauge() => IsoPipeThreadGeometry.GetGauge(this);

    /// <summary>Builds the cutting profile in millimetres, with an optional fit on a parallel thread.</summary>
    public ThreadGroove GetGroove(ThreadSide side, IsoPipeThreadClass? toleranceClass = null) => IsoPipeThreadGeometry.GetGroove(this, side, toleranceClass);

    /// <summary>Formats a catalogue designation such as <c>G 1/2</c> or <c>Rc 1 1/4</c>.</summary>
    public override string ToString() => NominalSize.Sixteenths == 0 ? string.Empty : $"{Series} {NominalSize}";
}

/// <summary>Looks up listed ISO 228-1 and ISO 7-1 pipe threads.</summary>
public static class IsoPipeThreadCatalogue
{
    private static readonly ImmutableArray<uint> GNominals =
        [1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 24, 28, 32, 36, 40, 44, 48, 56, 64, 72, 80, 88, 96];

    private static readonly ImmutableArray<IsoPipeThreadSize> GSizes = Build(IsoPipeThreadSeries.G);
    private static readonly ImmutableArray<IsoPipeThreadSize> RSizes = Build(IsoPipeThreadSeries.R);
    private static readonly ImmutableArray<IsoPipeThreadSize> RcSizes = Build(IsoPipeThreadSeries.Rc);
    private static readonly ImmutableArray<IsoPipeThreadSize> RpSizes = Build(IsoPipeThreadSeries.Rp);
    private static readonly ImmutableArray<IsoPipeThreadClass> GClasses = [IsoPipeThreadClass.Internal, IsoPipeThreadClass.A, IsoPipeThreadClass.B];
    private static readonly ImmutableArray<IsoPipeThreadClass> External = [IsoPipeThreadClass.External];
    private static readonly ImmutableArray<IsoPipeThreadClass> Internal = [IsoPipeThreadClass.Internal];

    /// <summary>Gets the listed sizes of a series in increasing nominal-size order.</summary>
    public static ImmutableArray<IsoPipeThreadSize> GetSizes(IsoPipeThreadSeries series) => series switch
    {
        IsoPipeThreadSeries.G => GSizes, IsoPipeThreadSeries.R => RSizes, IsoPipeThreadSeries.Rc => RcSizes, IsoPipeThreadSeries.Rp => RpSizes,
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The ISO pipe series is unrecognized."),
    };

    /// <summary>Gets the gauge condition or classes supported by a series.</summary>
    public static ImmutableArray<IsoPipeThreadClass> GetClasses(IsoPipeThreadSeries series) => series switch
    {
        IsoPipeThreadSeries.G => GClasses, IsoPipeThreadSeries.R => External, IsoPipeThreadSeries.Rc or IsoPipeThreadSeries.Rp => Internal,
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The ISO pipe series is unrecognized."),
    };

    /// <summary>Finds a listed ISO pipe thread by exact series and nominal size.</summary>
    public static bool TryFind(IsoPipeThreadSeries series, PipeNominalSize nominalSize, out IsoPipeThreadSize size)
    {
        size = default;
        if (series is < IsoPipeThreadSeries.G or > IsoPipeThreadSeries.Rp || !GNominals.Contains(nominalSize.Sixteenths) ||
            (series != IsoPipeThreadSeries.G && !IsIso7Size(nominalSize.Sixteenths)))
            return false;
        size = new(series, nominalSize);
        return true;
    }

    /// <summary>Parses an ISO pipe designation with a standard symbol and a spaced or hyphenated nominal size.</summary>
    public static bool TryParseDesignation(string? designation, out IsoPipeThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var text = string.Join(' ', designation.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries)).AsSpan();
        if (text.Length is < 2 or > 40)
            return false;
        var (series, length) = text switch
        {
            _ when text.StartsWith("Rc", StringComparison.Ordinal) => (IsoPipeThreadSeries.Rc, 2),
            _ when text.StartsWith("Rp", StringComparison.Ordinal) => (IsoPipeThreadSeries.Rp, 2),
            _ when text[0] == 'R' => (IsoPipeThreadSeries.R, 1),
            _ when text[0] == 'G' => (IsoPipeThreadSeries.G, 1),
            _ => (default, 0),
        };
        if (length == 0)
            return false;
        var nominal = text[length..].TrimStart();
        if (!PipeNominalSize.TryParse(nominal, out var nominalSize) || !TryFind(series, nominalSize, out var candidate))
            return false;
        if (!nominal.SequenceEqual(nominalSize.Format()) && !nominal.SequenceEqual(nominalSize.Format(hyphenated: true)))
            return false;
        size = candidate;
        return true;
    }

    internal static bool IsIso7Size(uint size) => GNominals.Contains(size) && size is not (10 or 14 or 18 or 28 or 36 or 44 or 56 or 72 or 88);

    internal static int GetThreadsPerInch(PipeNominalSize size) => size.Sixteenths switch
    {
        >= 16 => 11, >= 8 => 14, >= 4 => 19, _ => 28,
    };

    private static ImmutableArray<IsoPipeThreadSize> Build(IsoPipeThreadSeries series) =>
        [.. GNominals.Where(size => series == IsoPipeThreadSeries.G || IsIso7Size(size)).Select(size => new IsoPipeThreadSize(series, new(size)))];
}
