// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the listed Acme, Stub Acme and sanitary fitting series from solidcore/src/threads/acme.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>An inch-thread family with the Acme form.</summary>
public enum AcmeThreadSeries
{
    /// <summary>General-purpose and centralizing Acme.</summary>
    GeneralPurpose,
    /// <summary>The shallower Stub Acme profile.</summary>
    Stub,
    /// <summary>Acme threads for sanitary fittings.</summary>
    SanitaryFitting,
}

/// <summary>A fit class for an Acme thread.</summary>
public enum AcmeThreadClass
{
    /// <summary>General-purpose 2G.</summary>
    G2,
    /// <summary>General-purpose 3G.</summary>
    G3,
    /// <summary>General-purpose 4G.</summary>
    G4,
    /// <summary>Centralizing 2C.</summary>
    C2,
    /// <summary>Centralizing 3C.</summary>
    C3,
    /// <summary>Centralizing 4C.</summary>
    C4,
    /// <summary>Reduced-diameter centralizing 5C.</summary>
    C5,
    /// <summary>Reduced-diameter centralizing 6C.</summary>
    C6,
    /// <summary>The sanitary fitting fit class.</summary>
    Sanitary,
}

/// <summary>Gets Acme class names and compatible internal and external classes.</summary>
public static class AcmeThreadClasses
{
    private static readonly string[] Names = ["2G", "3G", "4G", "2C", "3C", "4C", "5C", "6C", "sanitary"];

    /// <summary>Gets the published fit class name.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The class is unrecognized.</exception>
    public static string GetName(AcmeThreadClass toleranceClass) => (uint)toleranceClass < (uint)Names.Length
        ? Names[(int)toleranceClass]
        : throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The Acme tolerance class is unrecognized.");

    /// <summary>Parses a published class name, ignoring surrounding whitespace and case.</summary>
    public static bool TryParse(string? name, out AcmeThreadClass toleranceClass)
    {
        var text = name?.Trim();
        var i = text is not null && text.All(char.IsAscii) ? Array.FindIndex(Names, value => value.Equals(text, StringComparison.OrdinalIgnoreCase)) : -1;
        toleranceClass = i >= 0 ? (AcmeThreadClass)i : default;
        return i >= 0;
    }

    /// <summary>Checks whether the external thread class can mate with the internal thread class.</summary>
    public static bool CanMate(AcmeThreadClass externalClass, AcmeThreadClass internalClass) => externalClass switch
    {
        AcmeThreadClass.G2 or AcmeThreadClass.G3 or AcmeThreadClass.G4 => internalClass is AcmeThreadClass.G2 or AcmeThreadClass.G3 or AcmeThreadClass.G4,
        AcmeThreadClass.C2 => internalClass is AcmeThreadClass.C2 or AcmeThreadClass.C3 or AcmeThreadClass.C4,
        AcmeThreadClass.C3 => internalClass is AcmeThreadClass.C3 or AcmeThreadClass.C4,
        AcmeThreadClass.C4 => internalClass == AcmeThreadClass.C4,
        AcmeThreadClass.C5 or AcmeThreadClass.C6 => internalClass is AcmeThreadClass.C5 or AcmeThreadClass.C6,
        AcmeThreadClass.Sanitary => internalClass == AcmeThreadClass.Sanitary,
        _ => false,
    };

    /// <summary>Gets the internal classes that mate with an external thread of the supplied class.</summary>
    public static ImmutableArray<AcmeThreadClass> GetInternalMates(AcmeThreadClass externalClass) =>
        [.. Enum.GetValues<AcmeThreadClass>().Where(internalClass => CanMate(externalClass, internalClass))];

    /// <summary>Gets the external classes that mate with an internal thread of the supplied class.</summary>
    public static ImmutableArray<AcmeThreadClass> GetExternalMates(AcmeThreadClass internalClass) =>
        [.. Enum.GetValues<AcmeThreadClass>().Where(externalClass => CanMate(externalClass, internalClass))];

    /// <summary>Indicates whether the fit is centralizing.</summary>
    public static bool IsCentralizing(AcmeThreadClass toleranceClass) => toleranceClass is >= AcmeThreadClass.C2 and <= AcmeThreadClass.C6;

    /// <summary>Indicates whether the fit uses a reduced basic major diameter.</summary>
    public static bool UsesReducedDiameter(AcmeThreadClass toleranceClass) => toleranceClass is AcmeThreadClass.C5 or AcmeThreadClass.C6;

    /// <summary>Indicates whether the thread series defines that class.</summary>
    public static bool IsInSeries(AcmeThreadClass toleranceClass, AcmeThreadSeries series) => series switch
    {
        AcmeThreadSeries.GeneralPurpose => (uint)toleranceClass < (uint)AcmeThreadClass.Sanitary,
        AcmeThreadSeries.Stub => toleranceClass == AcmeThreadClass.G2,
        AcmeThreadSeries.SanitaryFitting => toleranceClass == AcmeThreadClass.Sanitary,
        _ => false,
    };
}

/// <summary>A listed Acme thread and its exact nominal diameter and thread count.</summary>
public readonly record struct AcmeThreadSize
{
    private static readonly ImmutableArray<AcmeThreadClass> GeneralClasses = [AcmeThreadClass.G2, AcmeThreadClass.G3, AcmeThreadClass.G4];
    private static readonly ImmutableArray<AcmeThreadClass> GeneralAndCentralizingClasses =
        [.. GeneralClasses, AcmeThreadClass.C2, AcmeThreadClass.C3, AcmeThreadClass.C4, AcmeThreadClass.C5, AcmeThreadClass.C6];

    internal AcmeThreadSize(AcmeThreadSeries series, uint nominalUnits, ushort threadsPerInch, string? fittingSize = null)
    {
        Series = series;
        Nominal = new(nominalUnits);
        ThreadsPerInch = threadsPerInch;
        FittingSize = fittingSize;
    }

    /// <summary>The series that contains the size.</summary>
    public AcmeThreadSeries Series { get; }

    /// <summary>The exact nominal major diameter.</summary>
    public UnifiedThreadNominalSize Nominal { get; }

    /// <summary>The exact number of threads per inch.</summary>
    public ushort ThreadsPerInch { get; }

    /// <summary>The nominal fitting size for a sanitary thread, when applicable.</summary>
    public string? FittingSize { get; }

    /// <summary>Computes the basic diameters and thread height in inches.</summary>
    public AcmeThreadBasicDimensions GetBasicDimensions() => AcmeThreadGeometry.GetBasicDimensions(Series, Nominal.Inches, ThreadsPerInch);

    /// <summary>Gets the fit classes applicable at this nominal size.</summary>
    public ImmutableArray<AcmeThreadClass> GetAvailableClasses() => Series switch
    {
        AcmeThreadSeries.Stub => [AcmeThreadClass.G2],
        AcmeThreadSeries.SanitaryFitting => [AcmeThreadClass.Sanitary],
        _ => Nominal.Inches >= .5 ? GeneralAndCentralizingClasses : GeneralClasses,
    };

    /// <summary>Gets the class and side limits of this Acme thread in inches.</summary>
    /// <exception cref="KeyNotFoundException">The size does not offer the supplied class.</exception>
    public AcmeThreadClassLimits GetClassLimits(AcmeThreadClass toleranceClass, ThreadSide side) =>
        GetAvailableClasses().Contains(toleranceClass)
            ? AcmeThreadGeometry.GetClassLimits(Series, Nominal.Inches, ThreadsPerInch, toleranceClass, side)
            : throw new KeyNotFoundException("The Acme size does not offer this tolerance class.");

    /// <summary>Builds a basic or class-modelled cutting groove in millimetres.</summary>
    public ThreadGroove GetGroove(ThreadSide side, AcmeThreadClass? toleranceClass = null) =>
        AcmeThreadGeometry.GetGroove(Series, Nominal.Inches, ThreadsPerInch, side, toleranceClass);

    /// <summary>Formats the nominal inch size or sanitary fitting size.</summary>
    public string FormatNominal() => FittingSize ?? Nominal.Format();

    /// <summary>Formats the thread's designation as published in its standard.</summary>
    public override string ToString() => Nominal.TenThousandths == 0 ? string.Empty : Series switch
    {
        AcmeThreadSeries.SanitaryFitting => FormattableString.Invariant($"{Nominal.Inches:0.000}-{ThreadsPerInch} Acme form, sanitary fitting {FittingSize}"),
        AcmeThreadSeries.Stub => FormattableString.Invariant($"{FormatNominal()}-{ThreadsPerInch} Stub ACME"),
        _ => FormattableString.Invariant($"{FormatNominal()}-{ThreadsPerInch} ACME"),
    };
}

/// <summary>Looks up the published Acme, Stub Acme and sanitary fitting sizes.</summary>
public static class AcmeThreadCatalogue
{
    private const uint UnitsPerInch = UnifiedThreadNominalSize.UnitsPerInch;
    private static readonly string[] Names = ["Acme", "Stub Acme", "sanitary fitting"];
    private static readonly ImmutableArray<AcmeThreadSeries> SeriesOrder = [.. Enum.GetValues<AcmeThreadSeries>()];
    private static readonly (uint Sixteenths, ushort Tpi)[] AcmeSizes =
    [
        (4, 16), (5, 14), (6, 12), (7, 12), (8, 10), (10, 8), (12, 6), (14, 6), (16, 5), (18, 5), (20, 5), (22, 4),
        (24, 4), (28, 4), (32, 4), (36, 3), (40, 3), (44, 3), (48, 2), (56, 2), (64, 2), (72, 2), (80, 2),
    ];
    private static readonly (uint Thousandths, ushort Tpi, string Fitting)[] SanitarySizes =
        [(1462, 8, "1"), (1994, 8, "1-1/2"), (2526, 8, "2"), (3058, 8, "2-1/2"), (3590, 8, "3"), (4695, 6, "4")];
    private static readonly ImmutableArray<AcmeThreadSize>[] Sizes =
    [
        [.. AcmeSizes.Select(row => new AcmeThreadSize(AcmeThreadSeries.GeneralPurpose, row.Sixteenths * 625, row.Tpi))],
        [.. AcmeSizes.Select(row => new AcmeThreadSize(AcmeThreadSeries.Stub, row.Sixteenths * 625, row.Tpi))],
        [.. SanitarySizes.Select(row => new AcmeThreadSize(AcmeThreadSeries.SanitaryFitting, row.Thousandths * 10, row.Tpi, row.Fitting))],
    ];

    /// <summary>Gets all three catalogue series in published order.</summary>
    public static ImmutableArray<AcmeThreadSeries> Series => SeriesOrder;

    /// <summary>Gets the published name of the series.</summary>
    public static string GetSeriesName(AcmeThreadSeries series) => Names[GetSeriesIndex(series)];

    /// <summary>Parses a published series name or its common short form.</summary>
    public static bool TryParseSeries(string? name, out AcmeThreadSeries series)
    {
        series = name?.Trim().ToLowerInvariant() switch
        {
            "acme" or "general purpose" or "general purpose acme" => AcmeThreadSeries.GeneralPurpose,
            "stub acme" or "stub" => AcmeThreadSeries.Stub,
            "sanitary fitting" or "sanitary" or "sanitary fittings" => AcmeThreadSeries.SanitaryFitting,
            _ => (AcmeThreadSeries)(-1),
        };
        if ((int)series >= 0)
            return true;
        series = default;
        return false;
    }

    /// <summary>Gets the listed sizes in ascending diameter order.</summary>
    public static ImmutableArray<AcmeThreadSize> GetSizes(AcmeThreadSeries series) => Sizes[GetSeriesIndex(series)];

    /// <summary>Looks up the exact nominal diameter and whole thread count within a series.</summary>
    public static bool TryFind(AcmeThreadSeries series, UnifiedThreadNominalSize size, ushort threadsPerInch, out AcmeThreadSize thread)
    {
        thread = default;
        if ((uint)series >= (uint)Names.Length)
            return false;
        foreach (var candidate in Sizes[(int)series])
        {
            if (candidate.Nominal == size && candidate.ThreadsPerInch == threadsPerInch)
            {
                thread = candidate;
                return true;
            }
        }
        return false;
    }

    /// <summary>Looks up the listed inch diameter rounded to four decimal places and the exact whole thread count.</summary>
    public static bool TryFind(AcmeThreadSeries series, double majorDiameter, double threadsPerInch, out AcmeThreadSize thread)
    {
        thread = default;
        if (majorDiameter is not (> 0 and <= 100) || !UnifiedThreadGeometry.IsSupportedDimension(threadsPerInch) ||
            threadsPerInch != Math.Truncate(threadsPerInch))
            return false;
        var units = (uint)Math.Round(majorDiameter * UnitsPerInch, MidpointRounding.AwayFromZero);
        return TryFind(series, new(units), (ushort)threadsPerInch, out thread);
    }

    /// <summary>Looks up a general-purpose Acme thread by diameter and threads per inch.</summary>
    public static bool TryFind(double majorDiameter, double threadsPerInch, out AcmeThreadSize thread) =>
        TryFind(AcmeThreadSeries.GeneralPurpose, majorDiameter, threadsPerInch, out thread);

    /// <summary>Looks up an Acme, Stub Acme or sanitary fitting designation.</summary>
    public static bool TryParseDesignation(string? designation, out AcmeThreadSize thread)
    {
        thread = default;
        if (designation is null)
            return false;
        var text = designation.Trim().ToUpperInvariant();
        var sanitary = text.IndexOf("SANITARY", StringComparison.Ordinal);
        AcmeThreadSeries series;
        string? fitting = null;
        if (sanitary >= 0)
        {
            var words = text[sanitary..].Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (words.Length < 2 || words[0] != "SANITARY" || words[1] != "FITTING")
                return false;
            if (words.Length > 2)
                fitting = string.Join('-', words.Skip(2));
            text = text[..sanitary].Trim().TrimEnd(',').TrimEnd();
            if (text.EndsWith("ACME FORM", StringComparison.Ordinal))
                text = text[..^9].Trim().TrimEnd(',').TrimEnd();
            series = AcmeThreadSeries.SanitaryFitting;
        }
        else if (text.EndsWith("STUB ACME", StringComparison.Ordinal))
        {
            text = text[..^9].TrimEnd();
            series = AcmeThreadSeries.Stub;
        }
        else if (text.EndsWith("ACME", StringComparison.Ordinal))
        {
            text = text[..^4].TrimEnd();
            series = AcmeThreadSeries.GeneralPurpose;
        }
        else
        {
            return false;
        }

        var hyphen = text.LastIndexOf('-');
        if (hyphen < 0 || !TryParseNominal(text.AsSpan(0, hyphen).Trim(), out var nominal) ||
            !TryReadUnsigned(text.AsSpan(hyphen + 1).Trim(), out var count) || count > ushort.MaxValue ||
            !TryFind(series, nominal, (ushort)count, out var size) || (fitting is not null && fitting != size.FittingSize))
            return false;
        thread = size;
        return true;
    }

    private static bool TryParseNominal(ReadOnlySpan<char> text, out UnifiedThreadNominalSize nominal)
    {
        nominal = default;
        if (text.IsEmpty || text.Length > 16)
            return false;
        var slash = text.IndexOf('/');
        if (slash < 0)
        {
            var point = text.IndexOf('.');
            var digits = point < 0 ? text : text[..point];
            if ((point >= 0 && text.Length - point > 5) || (!digits.IsEmpty && digits[0] is '+' or '-' or '#'))
                return false;
            return UnifiedThreadNominalSize.TryParse(text.ToString(), out nominal);
        }

        var numeratorText = text[..slash].Trim();
        var space = numeratorText.LastIndexOfAny(' ', '-');
        uint whole = 0;
        if (space >= 0 && !TryReadUnsigned(numeratorText[..space].Trim(), out whole))
            return false;
        if (!TryReadUnsigned(numeratorText[(space + 1)..].Trim(), out var numerator) ||
            !TryReadUnsigned(text[(slash + 1)..].Trim(), out var denominator) ||
            numerator == 0 || denominator == 0 || numerator >= denominator)
            return false;
        var fraction = (ulong)numerator * UnitsPerInch;
        var units = (ulong)whole * UnitsPerInch + fraction / denominator;
        if (fraction % denominator != 0 || units > uint.MaxValue)
            return false;
        nominal = new((uint)units);
        return true;
    }

    private static bool TryReadUnsigned(ReadOnlySpan<char> text, out uint value) =>
        uint.TryParse(text, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out value) &&
        !text.IsEmpty && text[0] != '-' && !text.Contains('\0');

    private static int GetSeriesIndex(AcmeThreadSeries series) => (uint)series < (uint)Names.Length ? (int)series
        : throw new ArgumentOutOfRangeException(nameof(series), series, "The Acme series is unrecognized.");
}
