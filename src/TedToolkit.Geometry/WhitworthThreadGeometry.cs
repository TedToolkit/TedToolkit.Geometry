// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Whitworth fit and geometry rules in solidcore/src/threads/whitworth.rs and catalogue.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An H28 fit applicable to either side of an inch Whitworth thread.</summary>
public enum WhitworthThreadFit
{
    /// <summary>Close, H28 class 3.</summary>
    Close,
    /// <summary>Medium, H28 class 2.</summary>
    Medium,
    /// <summary>Free, H28 class 1 1/2.</summary>
    Free,
    /// <summary>Loose, H28 class 1.</summary>
    Loose,
}

/// <summary>The H28 support for inch thread tolerances or crest limits.</summary>
public enum WhitworthFitSource
{
    /// <summary>The H28 size and pitch are listed in table 149 or 150.</summary>
    HandbookTable,
    /// <summary>The H28 rule is evaluated beyond those tables.</summary>
    HandbookConstruction,
}

/// <summary>The exceptional published pitch of 23 BA and the value predicted by the series rule, in millimetres.</summary>
/// <param name="Number">The BA size number.</param>
/// <param name="PublishedPitch">The published pitch retained by the source.</param>
/// <param name="RulePitch">The pitch calculated by the series rule.</param>
public readonly record struct BritishAssociationPitchCorrection(byte Number, double PublishedPitch, double RulePitch);

/// <summary>The basic thread dimensions of an inch BSW or BSF size or a metric BA size.</summary>
/// <param name="MajorDiameter">The basic major diameter in the thread's unit.</param>
/// <param name="Pitch">The axial pitch in the thread's unit.</param>
/// <param name="ThreadsPerInch">The pitch in threads per inch for BSW and BSF.</param>
/// <param name="Depth">The radial thread depth in the thread's unit.</param>
/// <param name="PitchDiameter">The basic pitch diameter in the thread's unit.</param>
/// <param name="MinorDiameter">The basic minor diameter in the thread's unit.</param>
/// <param name="PitchCorrection">The published pitch exception, when applicable.</param>
public readonly record struct WhitworthThreadBasicDimensions(double MajorDiameter, double Pitch, double? ThreadsPerInch,
    double Depth, double PitchDiameter, double MinorDiameter, BritishAssociationPitchCorrection? PitchCorrection = null);

/// <summary>The printed and corrected values of an H28 pitch-limit cell, in inches.</summary>
/// <param name="PrintedMaximumPitchDiameter">The handbook's printed value.</param>
/// <param name="CorrectedMaximumPitchDiameter">The value from the fit rule.</param>
public readonly record struct WhitworthLimitCorrection(double PrintedMaximumPitchDiameter, double CorrectedMaximumPitchDiameter);

/// <summary>Size limits and allowances for one side of a BSW or BSF fit, in inches.</summary>
/// <param name="Fit">The handbook fit.</param>
/// <param name="Side">The thread side.</param>
/// <param name="Allowance">The external pitch allowance when applicable.</param>
/// <param name="PitchTolerance">The pitch diameter tolerance.</param>
/// <param name="Diameters">The limits supplied by the reference for each diameter.</param>
/// <param name="Source">How the size's fit limits are supported.</param>
/// <param name="Correction">The documented misprint and correction, when applicable.</param>
public readonly record struct WhitworthThreadClassLimits(WhitworthThreadFit Fit, ThreadSide Side, double? Allowance, double PitchTolerance,
    ThreadSizeLimits Diameters, WhitworthFitSource Source, WhitworthLimitCorrection? Correction);

/// <summary>The American truncated Whitworth crest limits of an inch size.</summary>
/// <param name="ScrewMajorMaximum">The external major diameter maximum.</param>
/// <param name="ScrewMajorTolerance">The external major diameter tolerance.</param>
/// <param name="NutMinorMinimum">The internal minor diameter minimum.</param>
/// <param name="NutMinorTolerance">The internal minor diameter tolerance.</param>
/// <param name="NutMinorMaximum">The internal minor diameter maximum.</param>
/// <param name="Source">How the size's crest limits are supported.</param>
public readonly record struct WhitworthTruncatedCrests(double ScrewMajorMaximum, double ScrewMajorTolerance, double NutMinorMinimum,
    double NutMinorTolerance, double NutMinorMaximum, WhitworthFitSource Source);

/// <summary>Evaluates basic dimensions, H28 fit and crest limits, and axial cutting grooves for the British thread series.</summary>
public static class WhitworthThreadGeometry
{
    private const double MillimetresPerInch = 25.4;

    /// <summary>Gets the fits in handbook order.</summary>
    public static ImmutableArray<WhitworthThreadFit> Fits { get; } =
        [WhitworthThreadFit.Close, WhitworthThreadFit.Medium, WhitworthThreadFit.Free, WhitworthThreadFit.Loose];

    /// <summary>Gets the handbook name of a fit, with its class number.</summary>
    public static string GetFitName(WhitworthThreadFit fit) => fit switch
    {
        WhitworthThreadFit.Close => "close (class 3)", WhitworthThreadFit.Medium => "medium (class 2)",
        WhitworthThreadFit.Free => "free (class 1 1/2)", WhitworthThreadFit.Loose => "loose (class 1)",
        _ => throw new ArgumentOutOfRangeException(nameof(fit), fit, "The Whitworth fit is unrecognized."),
    };

    /// <summary>Parses a fit by name or H28 class number.</summary>
    public static bool TryParseFit(string? name, out WhitworthThreadFit fit)
    {
        var text = name is null ? string.Empty : string.Join(' ', name.ToLowerInvariant().Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries));
        if (text.StartsWith("class ", StringComparison.Ordinal))
            text = text[6..];
        var parsed = text switch
        {
            "close" or "3" or "close (class 3)" => WhitworthThreadFit.Close,
            "medium" or "2" or "medium (class 2)" => WhitworthThreadFit.Medium,
            "free" or "1.5" or "1-1/2" or "1½" or "1 1/2" or "free (class 1 1/2)" => WhitworthThreadFit.Free,
            "loose" or "1" or "loose (class 1)" => WhitworthThreadFit.Loose,
            _ => (WhitworthThreadFit?)null,
        };
        fit = parsed.GetValueOrDefault();
        return parsed.HasValue;
    }

    /// <summary>Computes the basic dimensions of an inch Whitworth thread at an eighth-increment threads-per-inch count.</summary>
    public static WhitworthThreadBasicDimensions GetInchBasicDimensions(double diameterInches, double threadsPerInch) =>
        GetBasic(CheckInchDimensions(diameterInches, threadsPerInch));

    /// <summary>Computes the BA series rule pitch in millimetres, before applying the published correction for 23 BA.</summary>
    public static double GetBaRulePitch(byte number) => (double)RoundBaPitch(GetExactBaPitch(number));

    /// <summary>Computes the basic BA dimensions in millimetres for a number from 0 through 25.</summary>
    public static WhitworthThreadBasicDimensions GetBaBasicDimensions(byte number)
    {
        var exactPitch = GetExactBaPitch(number);
        var rulePitch = RoundBaPitch(exactPitch);
        var pitch = number == 23 ? .09m : rulePitch;
        var roundedMajor = 6 * Math.Pow((double)exactPitch, 1.2);
        var major = (decimal)ThreadNumberRounding.RoundHalfUp(roundedMajor, roundedMajor < 1 ? 2 : 1);
        var depth = .6m * pitch;
        var change = number == 23 ? new BritishAssociationPitchCorrection(number, (double)pitch, (double)rulePitch) : (BritishAssociationPitchCorrection?)null;
        return new((double)major, (double)pitch, null, (double)depth, (double)(major - depth), (double)(major - 2 * depth), change);
    }

    /// <summary>Computes the pitch tolerance of an inch Whitworth fit to four decimal places in inches.</summary>
    public static double GetPitchTolerance(double diameterInches, double threadsPerInch, WhitworthThreadFit fit) =>
        ToInches(GetTolerance(CheckInchDimensions(diameterInches, threadsPerInch), fit));

    /// <summary>Gets the H28 fit limits for an inch diameter and pitch. The result identifies table coverage or extrapolation.</summary>
    public static WhitworthThreadClassLimits GetInchClassLimits(double diameterInches, double threadsPerInch, WhitworthThreadFit fit, ThreadSide side)
    {
        var spec = CheckInchDimensions(diameterInches, threadsPerInch);
        return GetLimits(spec, fit, side, FindHandbookSize(spec));
    }

    /// <summary>Gets the American truncated-form crest limits for an inch diameter and pitch.</summary>
    public static WhitworthTruncatedCrests GetTruncatedCrests(double diameterInches, double threadsPerInch)
    {
        var spec = CheckInchDimensions(diameterInches, threadsPerInch);
        return BuildTruncatedCrests(spec, FindHandbookSize(spec).HasValue);
    }

    internal static WhitworthThreadBasicDimensions GetInchBasicDimensions(WhitworthThreadSize size) => GetBasic(FromSize(size));

    internal static WhitworthThreadClassLimits GetInchClassLimits(WhitworthThreadSize size, WhitworthThreadFit fit, ThreadSide side, bool allowExtrapolation)
    {
        if (!size.ThirtySeconds.HasValue || (!size.IsInHandbook && !allowExtrapolation))
            throw new KeyNotFoundException("This size has no class limits in the selected H28 source.");
        return GetLimits(FromSize(size), fit, side, size.IsInHandbook ? size : null);
    }

    internal static WhitworthTruncatedCrests GetTruncatedCrests(WhitworthThreadSize size)
    {
        if (!size.ThirtySeconds.HasValue)
            throw new KeyNotFoundException("The American truncated form is only available for inch Whitworth threads.");
        return BuildTruncatedCrests(FromSize(size), size.IsInHandbook);
    }

    internal static ThreadGroove GetGroove(WhitworthThreadSize size, ThreadSide side, WhitworthThreadFit? fit)
    {
        CheckSide(side);
        var basic = size.GetBasicDimensions();
        var isBa = size.Series == WhitworthThreadSeries.Ba;
        var scale = isBa ? 1.0 : MillimetresPerInch;
        var flank = double.DegreesToRadians(isBa ? 23.75 : 27.5);
        var major = basic.MajorDiameter * scale;
        var minor = basic.MinorDiameter * scale;
        var pitchDiameter = basic.PitchDiameter * scale;
        var (crest, root) = side == ThreadSide.External ? (major, minor) : (minor, major);
        if (!ThreadGroove.TryCreateParallel(side, flank, flank, crest, pitchDiameter, root, (major - minor) / 2, basic.Pitch * scale, out var groove))
            throw new ArgumentException("The basic Whitworth form has no cuttable groove.");
        if (fit is not { } selected)
            return groove;
        var limits = size.GetClassLimits(selected, side).Diameters;
        if (!groove.TryPlaceParallel(limits, pitchDiameter, major, minor, scale, out var modelled))
            throw new ArgumentException("The middle of this fit has no cuttable groove.", nameof(fit));
        return modelled;
    }

    private static WhitworthThreadClassLimits GetLimits(InchThreadSpec spec, WhitworthThreadFit fit, ThreadSide side, WhitworthThreadSize? handbookSize)
    {
        CheckSide(side);
        var tolerance = GetTolerance(spec, fit);
        var nominalPitch = spec.Major - spec.Depth;
        double? allowance;
        ThreadSizeLimits limits;
        WhitworthLimitCorrection? correction = null;
        if (side == ThreadSide.External)
        {
            var delta = fit == WhitworthThreadFit.Loose ? RoundUnits(283205L * 8, 1000L * spec.Eighths) : 0;
            allowance = ToInches(delta);
            var maximum = nominalPitch - delta;
            limits = new(default, new(ToInches(maximum - tolerance), ToInches(maximum)), new(Maximum: ToInches(spec.Minor)));
            if (handbookSize is { Series: WhitworthThreadSeries.Bsw, ThirtySeconds: 72 } && fit == WhitworthThreadFit.Loose)
                correction = new(2.0818, ToInches(maximum));
        }
        else
        {
            allowance = null;
            var nutMax = spec.Minor + GetNutMinorBand(spec.Eighths);
            limits = new(new(Minimum: ToInches(spec.Major)), new(ToInches(nominalPitch), ToInches(nominalPitch + tolerance)), new(Maximum: ToInches(nutMax)));
        }
        if (limits.GetIssue() != ThreadSizeLimitIssue.None)
            throw new ArgumentException("The Whitworth fit produces invalid or unordered diameter limits.");
        return new(fit, side, allowance, ToInches(tolerance), limits, handbookSize.HasValue ? WhitworthFitSource.HandbookTable : WhitworthFitSource.HandbookConstruction, correction);
    }

    private static WhitworthTruncatedCrests BuildTruncatedCrests(InchThreadSpec spec, bool inHandbook)
    {
        const long crestSegment = 147835L * 8;
        var denominator = 100L * spec.Eighths;
        var screwMaximum = RoundUnits(spec.Major * denominator - crestSegment, denominator);
        var screwTolerance = RoundUnits(52L * 80 + 30L * spec.Eighths, spec.Eighths);
        if (screwMaximum - screwTolerance <= 0)
            throw new ArgumentException("The smallest truncated screw crest is nonpositive.");
        var nutMinimum = RoundUnits(spec.Minor * denominator + crestSegment, denominator);
        var nutMaximum = spec.Minor + GetNutMinorBand(spec.Eighths);
        return new(ToInches(screwMaximum), ToInches(screwTolerance), ToInches(nutMinimum), ToInches(nutMaximum - nutMinimum),
            ToInches(nutMaximum), inHandbook ? WhitworthFitSource.HandbookTable : WhitworthFitSource.HandbookConstruction);
    }

    private static long GetNutMinorBand(ushort eighths)
    {
        var offset = eighths >= 26 * 8 ? 40 : eighths >= 22 * 8 ? 50 : 70;
        return RoundUnits(16000L + offset * eighths, eighths);
    }

    private static long GetTolerance(InchThreadSpec spec, WhitworthThreadFit fit)
    {
        var diameter = ToInches(spec.Major);
        var value = .002 * Math.Pow(diameter, 1.0 / 3.0) + .003 * Math.Sqrt(diameter) + .005 * Math.Sqrt(1 / (spec.Eighths / 8.0));
        var scaled = fit switch
        {
            WhitworthThreadFit.Close => 2 * value / 3, WhitworthThreadFit.Medium => value,
            WhitworthThreadFit.Free or WhitworthThreadFit.Loose => 1.5 * value,
            _ => throw new ArgumentOutOfRangeException(nameof(fit), fit, "The Whitworth fit is unrecognized."),
        };
        return (long)(ThreadNumberRounding.RoundDecimalToEven(scaled, 12, 4) * 10000);
    }

    private static WhitworthThreadBasicDimensions GetBasic(InchThreadSpec spec)
    {
        var tpi = spec.Eighths / 8.0;
        return new(ToInches(spec.Major), 1 / tpi, tpi, ToInches(spec.Depth), ToInches(spec.Major - spec.Depth), ToInches(spec.Minor));
    }

    private static WhitworthThreadSize? FindHandbookSize(InchThreadSpec spec)
    {
        foreach (var series in WhitworthThreadCatalogue.InchSeries)
        foreach (var size in WhitworthThreadCatalogue.GetSizes(series))
        {
            if (size.IsInHandbook && size.ThreadsPerInchEighths == spec.Eighths && RoundSize(size.ThirtySeconds!.Value) == spec.Major)
                return size;
        }
        return null;
    }

    private static InchThreadSpec CheckInchDimensions(double diameterInches, double threadsPerInch)
    {
        if (diameterInches is not (> 0 and <= 1000))
            throw new ArgumentOutOfRangeException(nameof(diameterInches), "The diameter must be positive and at most 1,000 inches.");
        if (threadsPerInch is not (> 0 and <= 1000))
            throw new ArgumentOutOfRangeException(nameof(threadsPerInch), "The threads-per-inch count must be positive and at most 1,000.");
        var count = threadsPerInch * 8;
        if (count != Math.Truncate(count))
            throw new ArgumentException("The threads-per-inch count must be a multiple of one eighth.", nameof(threadsPerInch));
        var units = (long)(ThreadNumberRounding.RoundDecimalToEven(diameterInches, 4, 4) * 10000);
        var spec = new InchThreadSpec(units, (ushort)count);
        if (spec.Minor <= 0)
            throw new ArgumentException("The pitch leaves a nonpositive minor diameter.", nameof(threadsPerInch));
        return spec;
    }

    private static InchThreadSpec FromSize(WhitworthThreadSize size) => size.ThirtySeconds is { } diameter && size.ThreadsPerInchEighths is { } eighths
        ? new(RoundSize(diameter), eighths) : throw new ArgumentException("Select a listed inch Whitworth size.", nameof(size));

    private static long RoundSize(ushort thirtySeconds) => RoundUnits(thirtySeconds * 3125L, 10);
    private static double ToInches(long units) => units / 10000.0;

    private static long RoundUnits(long numerator, long denominator)
    {
        var (whole, remainder) = long.DivRem(numerator, denominator);
        var comparison = (2 * remainder).CompareTo(denominator);
        return comparison > 0 || (comparison == 0 && whole % 2 != 0) ? whole + 1 : whole;
    }

    private static decimal GetExactBaPitch(byte number)
    {
        if (number > 25)
            throw new ArgumentOutOfRangeException(nameof(number), number, "A BA number must be from 0 to 25.");
        var pitch = 1m;
        for (var count = 0; count < number; count++)
            pitch *= .9m;
        return pitch;
    }

    private static decimal RoundBaPitch(decimal exact) => decimal.Round(exact, exact < .1m ? 3 : 2, MidpointRounding.AwayFromZero);

    private static void CheckSide(ThreadSide side)
    {
        if (side is not (ThreadSide.Internal or ThreadSide.External))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
    }

    private readonly record struct InchThreadSpec(long Major, ushort Eighths)
    {
        internal long Depth => RoundUnits(640327L * 8, 100L * Eighths);
        internal long Minor => Major - 2 * Depth;
    }
}
