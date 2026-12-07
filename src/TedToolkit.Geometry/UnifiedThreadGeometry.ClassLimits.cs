// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the H28 engineering formulas and printed exceptions in solidcore/src/threads/unified.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Selects how Unified limits of size handle differences between the formula and handbook.</summary>
public enum UnifiedThreadLimitMode
{
    /// <summary>Use the handbook's stated exceptions when computing a listed row with its standard engagement.</summary>
    Handbook,
    /// <summary>Calculate limits from the formulas and rounding rules.</summary>
    Construction,
}

/// <summary>Identifies the rule for the length of engagement in the tolerance calculation.</summary>
public enum UnifiedThreadEngagementKind
{
    /// <summary>Use the nominal diameter as the length of engagement.</summary>
    OneDiameter,
    /// <summary>Use nine thread pitches as the length of engagement.</summary>
    NinePitches,
    /// <summary>Use the length of engagement supplied by the caller.</summary>
    Given,
}

/// <summary>The dimensions used to calculate the tolerance. Linear dimensions are in inches.</summary>
/// <param name="Kind">The rule that supplies the length.</param>
/// <param name="Length">The axial length of engagement.</param>
/// <param name="BasisDiameter">The diameter used by the tolerance formula.</param>
public readonly record struct UnifiedThreadEngagement(UnifiedThreadEngagementKind Kind, double Length, double BasisDiameter);

/// <summary>A Unified thread limit or tolerance quantity in inches.</summary>
public enum UnifiedThreadQuantity
{
    /// <summary>The external allowance.</summary>
    Allowance,
    /// <summary>The upper major diameter.</summary>
    MajorMaximum,
    /// <summary>The lower major diameter.</summary>
    MajorMinimum,
    /// <summary>The upper pitch diameter.</summary>
    PitchMaximum,
    /// <summary>The lower pitch diameter.</summary>
    PitchMinimum,
    /// <summary>The pitch diameter tolerance.</summary>
    PitchTolerance,
    /// <summary>The upper minor diameter.</summary>
    MinorMaximum,
    /// <summary>The lower minor diameter.</summary>
    MinorMinimum,
}

/// <summary>A handbook value that is inconsistent with its own row and excluded from the calculations.</summary>
/// <param name="Size">The handbook's nominal size.</param>
/// <param name="Tpi">The handbook's thread count per inch.</param>
/// <param name="Series">The series of the row.</param>
/// <param name="ToleranceClass">The class of the row.</param>
/// <param name="Quantity">The affected quantity.</param>
/// <param name="PrintedValue">The value as printed, in inches.</param>
/// <param name="Source">The handbook location and the reason for retaining the calculated value.</param>
public readonly record struct UnifiedThreadHandbookMisprint(UnifiedThreadNominalSize Size, UnifiedThreadTpi Tpi,
    UnifiedThreadSeries Series, UnifiedThreadClass ToleranceClass, UnifiedThreadQuantity Quantity, decimal PrintedValue, string Source);

/// <summary>A limit that changes when a handbook value is retained.</summary>
/// <param name="Quantity">The affected quantity.</param>
/// <param name="Value">The result including the handbook change, in inches.</param>
/// <param name="Construction">The formula-based value in inches.</param>
/// <param name="IsPrintedValue">Whether the quantity is the retained cell itself or was calculated from it.</param>
public readonly record struct UnifiedThreadAdjustedLimit(UnifiedThreadQuantity Quantity, double Value, double Construction, bool IsPrintedValue);

/// <summary>Class limits for a Unified thread. Linear dimensions are in inches.</summary>
/// <param name="ToleranceClass">The external or internal fit class.</param>
/// <param name="Side">The side associated with the fit class.</param>
/// <param name="Allowance">The external allowance, or null for an internal thread.</param>
/// <param name="PitchTolerance">The pitch diameter tolerance.</param>
/// <param name="Limits">The diameter limits. The external lower minor diameter and internal upper major diameter are absent.</param>
/// <param name="MinorMinimumAtFourPlaces">The underlying four-place value when the lower minor diameter is printed at three places.</param>
/// <param name="MinorMaximumAtFourPlaces">The underlying four-place value when the upper minor diameter is printed at three places.</param>
/// <param name="Engagement">The length and basis diameter used by the tolerance formula.</param>
/// <param name="AdjustedLimits">Differences caused by values retained from the handbook for this row.</param>
/// <param name="Misprint">A documented inconsistency excluded from the calculations, if present.</param>
/// <param name="IsHandbookRow">Whether the result uses handbook values for a listed size and class.</param>
public sealed record UnifiedThreadClassLimits(UnifiedThreadClass ToleranceClass, ThreadSide Side, double? Allowance,
    double PitchTolerance, ThreadSizeLimits Limits, double? MinorMinimumAtFourPlaces, double? MinorMaximumAtFourPlaces,
    UnifiedThreadEngagement Engagement, ImmutableArray<UnifiedThreadAdjustedLimit> AdjustedLimits,
    UnifiedThreadHandbookMisprint? Misprint, bool IsHandbookRow);

public static partial class UnifiedThreadGeometry
{
    private const double ThreeDecimalMinorFrom = .138 - 1e-9;

    // Bounds and representative diameters from handbook tables 3.2 and 3.3.
    private static readonly (double Above, double UpTo, double Basis)[] EngagementDiameterBands =
    [
        (.0470, .0781, .0625), (.0781, .1094, .09375), (.1094, .1562, .125), (.1562, .2188, .1875),
        (.2188, .3125, .25), (.3125, .4375, .375), (.4375, .5625, .5), (.5625, .6875, .625),
        (.6875, .875, .75), (.875, 1.125, 1.0), (1.125, 1.375, 1.25), (1.375, 1.625, 1.5),
        (1.625, 1.875, 1.75), (1.875, 2.25, 2.0), (2.25, 2.75, 2.5), (2.75, 3.25, 3.0),
        (3.25, 3.75, 3.5), (3.75, 4.5, 4.0), (4.5, 5.5, 5.0), (5.5, 7.0, 6.0), (7.0, 9.0, 8.0),
        (9.0, 11.0, 10.0), (11.0, 13.0, 12.0),
    ];

    // Only the directly printed cells enter the construction. Dependent quantities are recalculated.
    private static readonly (uint Size, ushort Tpi, UnifiedThreadSeries Series, UnifiedThreadClass Class, UnifiedThreadQuantity Quantity, decimal Value)[] RetainedCells =
    [
        (6_250, 11, UnifiedThreadSeries.Unc, UnifiedThreadClass.A1, UnifiedThreadQuantity.Allowance, .0016m),
        (6_250, 11, UnifiedThreadSeries.Unc, UnifiedThreadClass.A2, UnifiedThreadQuantity.Allowance, .0016m),
        (8_125, 16, UnifiedThreadSeries.Un16, UnifiedThreadClass.A2, UnifiedThreadQuantity.PitchTolerance, .0049m),
        (8_750, 16, UnifiedThreadSeries.Un16, UnifiedThreadClass.A2, UnifiedThreadQuantity.PitchTolerance, .0049m),
        (21_875, 16, UnifiedThreadSeries.Uns, UnifiedThreadClass.A3, UnifiedThreadQuantity.PitchMinimum, 2.1428m),
        (1_900, 36, UnifiedThreadSeries.Uns, UnifiedThreadClass.B2, UnifiedThreadQuantity.MinorMaximum, .166m),
        (15_000, 18, UnifiedThreadSeries.Unef, UnifiedThreadClass.B2, UnifiedThreadQuantity.MinorMaximum, 1.452m),
        (23_750, 6, UnifiedThreadSeries.Un6, UnifiedThreadClass.B2, UnifiedThreadQuantity.MinorMaximum, 2.226m),
    ];

    private static readonly UnifiedThreadHandbookMisprint[] Misprints =
    [
        new(new(60_000), UnifiedThreadTpi.FromWhole(4), UnifiedThreadSeries.Un4, UnifiedThreadClass.A2, UnifiedThreadQuantity.PitchMaximum, 5.8338m,
            "Text line 5075: the row's own pitch minimum 5.8215 plus its tolerance .0124 is 5.8339, as is its basic pitch diameter 5.8376 less allowance .0037."),
        new(new(4_375), UnifiedThreadTpi.FromWhole(36), UnifiedThreadSeries.Uns, UnifiedThreadClass.A2, UnifiedThreadQuantity.Allowance, .0011m,
            "Text line 7258: the allowance repeats the 7/16-27 line above. The row's major maximum .4365 and pitch maximum .4185 use .0010."),
    ];

    /// <summary>Gets the standard engagement for the series at the supplied inch diameter and thread count.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The series is unrecognized or an input is outside the supported domain.</exception>
    /// <exception cref="ArgumentException">The pitch is too coarse to produce a positive minor diameter.</exception>
    public static UnifiedThreadEngagement GetEngagement(double majorDiameter, double threadsPerInch, UnifiedThreadSeries series)
    {
        GetBasicDimensions(majorDiameter, threadsPerInch);
        CheckSeries(series);
        return FindEngagement(majorDiameter, threadsPerInch, series);
    }

    /// <summary>Gets the unscaled class 2A pitch tolerance in inches, with each formula term rounded to six decimal places.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The series is unrecognized or an input is outside the supported domain.</exception>
    /// <exception cref="ArgumentException">The pitch is too coarse to produce a positive minor diameter.</exception>
    public static decimal GetClass2APitchTolerance(double majorDiameter, double threadsPerInch, UnifiedThreadSeries series)
    {
        var basic = GetBasicDimensions(majorDiameter, threadsPerInch);
        CheckSeries(series);
        return CalculatePitchTolerance(basic.Pitch, FindEngagement(majorDiameter, threadsPerInch, series));
    }

    /// <summary>Computes Unified limits of size for a listed or custom diameter and thread count.</summary>
    /// <param name="majorDiameter">The nominal diameter in inches.</param>
    /// <param name="threadsPerInch">The exact or fractional thread count per inch.</param>
    /// <param name="series">The series that supplies the standard engagement rule.</param>
    /// <param name="toleranceClass">The external or internal tolerance class.</param>
    /// <param name="engagementLength">A custom axial engagement length in inches. Supplying a value uses the formula-based limits.</param>
    /// <param name="mode">Whether the standard handbook exceptions apply.</param>
    /// <exception cref="ArgumentOutOfRangeException">The series, class or mode is unrecognized, or a dimension is nonfinite, nonpositive or greater than 1,000.</exception>
    /// <exception cref="ArgumentException">The basic thread or the rounded limits cannot describe a valid thread.</exception>
    public static UnifiedThreadClassLimits GetClassLimits(double majorDiameter, double threadsPerInch, UnifiedThreadSeries series,
        UnifiedThreadClass toleranceClass, double? engagementLength = null, UnifiedThreadLimitMode mode = UnifiedThreadLimitMode.Handbook)
    {
        var basic = GetBasicDimensions(majorDiameter, threadsPerInch);
        CheckSeries(series);
        var side = UnifiedThreadClasses.GetSide(toleranceClass);
        if (mode is not (UnifiedThreadLimitMode.Handbook or UnifiedThreadLimitMode.Construction))
            throw new ArgumentOutOfRangeException(nameof(mode), mode, "The Unified thread limit mode is unrecognized.");
        if (engagementLength is double specified && !IsSupportedDimension(specified))
            throw new ArgumentOutOfRangeException(nameof(engagementLength), specified, "The engagement length in inches must be above zero and at most 1,000.");

        var major = RoundExactly(majorDiameter);
        var rootDepth = RoundExactly(ExternalMinorFactor * basic.Pitch);
        var minorBase = RoundExactly(basic.InternalMinorDiameter, 4);
        var printThreePlaces = majorDiameter >= ThreeDecimalMinorFrom;
        if (decimal.Round(major - rootDepth, 4) > (printThreePlaces ? decimal.Round(minorBase, 3) : minorBase))
            throw new ArgumentException("The pitch is so fine that the rounded minor diameters of the external and internal threads would cross.", nameof(threadsPerInch));

        var engagement = FindEngagement(majorDiameter, threadsPerInch, series);
        if (engagementLength is double length)
            engagement = new(UnifiedThreadEngagementKind.Given, length, engagement.BasisDiameter);
        var tolerance = CalculatePitchTolerance(basic.Pitch, engagement);
        var plain = Construct(toleranceClass, side, basic, major, rootDepth, minorBase, tolerance, printThreePlaces, null);
        var useHandbook = mode == UnifiedThreadLimitMode.Handbook && !engagementLength.HasValue;

        var retained = useHandbook
            ? RetainedCells.Where(cell => cell.Series == series && cell.Class == toleranceClass && cell.Tpi == threadsPerInch &&
                IsRowSize(cell.Size, majorDiameter)).ToDictionary(cell => cell.Quantity, cell => cell.Value)
            : null;
        var actual = retained is { Count: > 0 }
            ? Construct(toleranceClass, side, basic, major, rootDepth, minorBase, tolerance, printThreePlaces, retained)
            : plain;
        var limits = actual.ToLimits();
        var issue = limits.GetIssue();
        if (issue != ThreadSizeLimitIssue.None)
            throw new ArgumentException($"The rounded Unified thread limits cannot describe a valid thread ({issue}).", nameof(threadsPerInch));

        var adjustments = ImmutableArray.CreateBuilder<UnifiedThreadAdjustedLimit>();
        if (retained is { Count: > 0 })
        {
            foreach (var quantity in Enum.GetValues<UnifiedThreadQuantity>())
            {
                if (actual.Get(quantity) is decimal given && plain.Get(quantity) is decimal computed && given != computed)
                    adjustments.Add(new(quantity, (double)given, (double)computed, retained.ContainsKey(quantity)));
            }
        }

        UnifiedThreadHandbookMisprint? misprint = Misprints.Where(cell => cell.Tpi.Value == threadsPerInch &&
            cell.ToleranceClass == toleranceClass && IsRowSize(cell.Size.TenThousandths, majorDiameter))
            .Select(cell => (UnifiedThreadHandbookMisprint?)cell).FirstOrDefault();
        var isHandbookRow = useHandbook && UnifiedThreadCatalogue.TryFind(series, majorDiameter, threadsPerInch, out var size) &&
            IsRowSize(size.Nominal.TenThousandths, majorDiameter) && size.IsPrintedInLimitsTable(toleranceClass);
        return new(toleranceClass, side, (double?)actual.Allowance, (double)actual.PitchTolerance, limits,
            (double?)actual.FourPlaceMinimum, (double?)actual.FourPlaceMaximum, engagement, adjustments.ToImmutable(), misprint, isHandbookRow);
    }

    private static void CheckSeries(UnifiedThreadSeries series)
    {
        if (series is < UnifiedThreadSeries.Unc or > UnifiedThreadSeries.Uns)
            throw new ArgumentOutOfRangeException(nameof(series), series, "The Unified thread series is unrecognized.");
    }

    private static bool IsRowSize(uint units, double diameter) =>
        Math.Abs(new UnifiedThreadNominalSize(units).Inches - diameter) < 1e-9;

    private static UnifiedThreadEngagement FindEngagement(double diameter, double tpi, UnifiedThreadSeries series)
    {
        if (series is UnifiedThreadSeries.Unc or UnifiedThreadSeries.Unf or UnifiedThreadSeries.Un4 or UnifiedThreadSeries.Un6 or UnifiedThreadSeries.Un8 ||
            (Math.Abs(diameter - 1) < 1e-9 && tpi == 14))
            return new(UnifiedThreadEngagementKind.OneDiameter, diameter, diameter);
        foreach (var (above, upTo, basis) in EngagementDiameterBands)
        {
            if (above < diameter && diameter <= upTo + 1e-9)
                return new(UnifiedThreadEngagementKind.NinePitches, 9 / tpi, basis);
        }
        return new(UnifiedThreadEngagementKind.NinePitches, 9 / tpi, diameter);
    }

    private static decimal CalculatePitchTolerance(double pitch, UnifiedThreadEngagement engagement) =>
        RoundExactly(.0015 * Math.Pow(engagement.BasisDiameter, 1.0 / 3), 6) +
        RoundExactly(.0015 * Math.Pow(engagement.Length, .5), 6) +
        RoundExactly(.015 * Math.Pow(pitch, 2.0 / 3), 6);

    // The handbook rounds the binary input to twelve places before decimal arithmetic.
    internal static decimal RoundExactly(double value, int places = 12) => ThreadNumberRounding.RoundDecimalToEven(value, 12, places);

    private static decimal? RetainedValue(Dictionary<UnifiedThreadQuantity, decimal>? retained, UnifiedThreadQuantity quantity) =>
        retained is not null && retained.TryGetValue(quantity, out var value) ? value : null;

    private static ConstructedLimits Construct(UnifiedThreadClass toleranceClass, ThreadSide side, UnifiedThreadBasicDimensions basic,
        decimal major, decimal rootDepth, decimal minorBase, decimal tolerance, bool printThreePlaces,
        Dictionary<UnifiedThreadQuantity, decimal>? retained)
    {
        var factor = toleranceClass switch
        {
            UnifiedThreadClass.A1 => 1.5m,
            UnifiedThreadClass.B1 => 1.95m,
            UnifiedThreadClass.A2 => 1m,
            UnifiedThreadClass.B2 => 1.3m,
            UnifiedThreadClass.A3 => .75m,
            _ => .975m,
        };
        var pitchTolerance = RetainedValue(retained, UnifiedThreadQuantity.PitchTolerance) ?? decimal.Round(tolerance * factor, 4);
        var pitchBase = RoundExactly(basic.PitchDiameter, 4);
        if (side == ThreadSide.External)
        {
            var allowance = RetainedValue(retained, UnifiedThreadQuantity.Allowance) ??
                (toleranceClass == UnifiedThreadClass.A3 ? 0 : decimal.Round(.3m * tolerance, 4));
            var majorMaximum = major - allowance;
            var majorTolerance = RoundExactly((toleranceClass == UnifiedThreadClass.A1 ? .09 : .06) * Math.Pow(basic.Pitch, 2.0 / 3), 4);
            var pitchMaximum = pitchBase - allowance;
            var pitchMinimum = RetainedValue(retained, UnifiedThreadQuantity.PitchMinimum) ?? pitchMaximum - pitchTolerance;
            var minorMaximum = RetainedValue(retained, UnifiedThreadQuantity.MinorMaximum) ?? decimal.Round(majorMaximum - rootDepth, 4);
            return new(allowance, majorMaximum, majorMaximum - majorTolerance, pitchMaximum, pitchMinimum,
                pitchMaximum - pitchMinimum, minorMaximum, null, null, null);
        }

        var minorLimit = minorBase + RoundExactly(GetInternalMinorTolerance(basic, toleranceClass), 4);
        decimal? fourPlaceMinimum = printThreePlaces ? minorBase : null;
        decimal? fourPlaceMaximum = printThreePlaces && toleranceClass is UnifiedThreadClass.B1 or UnifiedThreadClass.B2 ? minorLimit : null;
        var internalMinorMinimum = fourPlaceMinimum.HasValue ? decimal.Round(minorBase, 3) : minorBase;
        var internalMinorMaximum = RetainedValue(retained, UnifiedThreadQuantity.MinorMaximum) ??
            (fourPlaceMaximum.HasValue ? decimal.Round(minorLimit, 3) : minorLimit);
        var internalPitchMaximum = pitchBase + pitchTolerance;
        var internalPitchMinimum = RetainedValue(retained, UnifiedThreadQuantity.PitchMinimum) ?? pitchBase;
        return new(null, null, major, internalPitchMaximum, internalPitchMinimum, internalPitchMaximum - internalPitchMinimum,
            internalMinorMaximum, internalMinorMinimum, fourPlaceMinimum, fourPlaceMaximum);
    }

    private static double GetInternalMinorTolerance(UnifiedThreadBasicDimensions basic, UnifiedThreadClass toleranceClass)
    {
        var pitch = basic.Pitch;
        var lowerGrade = toleranceClass is UnifiedThreadClass.B1 or UnifiedThreadClass.B2;
        var regular = .25 * pitch - .4 * pitch * pitch;
        if (lowerGrade && basic.MajorDiameter >= .25)
            return basic.ThreadsPerInch < 4 ? .15 * pitch : regular;

        var small = .05 * Math.Pow(pitch, 2.0 / 3) + .03 * pitch / basic.MajorDiameter - .002;
        var low = lowerGrade ? regular : basic.ThreadsPerInch >= 13 ? .23 * pitch - 1.5 * pitch * pitch : .120 * pitch;
        return Math.Max(Math.Min(small, .394 * pitch), low);
    }

    private readonly record struct ConstructedLimits(decimal? Allowance, decimal? MajorMaximum, decimal? MajorMinimum,
        decimal PitchMaximum, decimal PitchMinimum, decimal PitchTolerance, decimal MinorMaximum, decimal? MinorMinimum,
        decimal? FourPlaceMinimum, decimal? FourPlaceMaximum)
    {
        internal decimal? Get(UnifiedThreadQuantity quantity) => quantity switch
        {
            UnifiedThreadQuantity.Allowance => Allowance,
            UnifiedThreadQuantity.MajorMaximum => MajorMaximum,
            UnifiedThreadQuantity.MajorMinimum => MajorMinimum,
            UnifiedThreadQuantity.PitchMaximum => PitchMaximum,
            UnifiedThreadQuantity.PitchMinimum => PitchMinimum,
            UnifiedThreadQuantity.PitchTolerance => PitchTolerance,
            UnifiedThreadQuantity.MinorMaximum => MinorMaximum,
            _ => MinorMinimum,
        };

        internal ThreadSizeLimits ToLimits() => new(new((double?)MajorMinimum, (double?)MajorMaximum),
            new((double)PitchMinimum, (double)PitchMaximum), new((double?)MinorMinimum, (double)MinorMaximum));
    }
}
