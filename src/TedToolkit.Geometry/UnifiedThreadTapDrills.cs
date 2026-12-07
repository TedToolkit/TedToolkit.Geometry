// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Unified tap drills in solidcore/src/threads/tap_drills.rs and threads/catalogue.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>The available readings of a Unified handbook tap drill.</summary>
[Flags]
public enum UnifiedTapDrillEditions
{
    /// <summary>No handbook reading.</summary>
    None = 0,
    /// <summary>The 1969 Federal Handbook H28.</summary>
    Handbook1969 = 1,
    /// <summary>The 1991 federal Unified thread standard.</summary>
    FederalStandard1991 = 2,
}

/// <summary>The table and fit classes for which a drill is published.</summary>
public enum UnifiedTapDrillTable
{
    /// <summary>The ISO 2306 table for the thread series.</summary>
    Iso2306,
    /// <summary>Handbook H28 table A3.1 for classes 1B and 2B.</summary>
    HandbookClasses1BAnd2B,
    /// <summary>Handbook H28 table A3.2 for class 3B.</summary>
    HandbookClass3B,
}

/// <summary>A handbook tap-drill table quantity that can carry a printed correction.</summary>
public enum UnifiedTapDrillQuantity
{
    /// <summary>The percentage of thread at the drill diameter.</summary>
    PercentOfThread,
    /// <summary>The probable mean oversize in inches.</summary>
    ProbableOversize,
    /// <summary>The percentage of thread at the probable hole diameter.</summary>
    PercentAtProbableHole,
}

/// <summary>A printed drill value that differs from the handbook formula.</summary>
/// <param name="Quantity">The corrected quantity.</param>
/// <param name="Printed">The printed value.</param>
/// <param name="Rule">The formula's value.</param>
public readonly record struct UnifiedTapDrillCorrection(UnifiedTapDrillQuantity Quantity, double Printed, double Rule);

/// <summary>A tap-drill entry from ISO 2306 or the Federal Handbook H28.</summary>
/// <param name="Table">The source table and applicable fit classes.</param>
/// <param name="DiameterMillimetres">The drill diameter in millimetres.</param>
/// <param name="DiameterInches">The published diameter in inches when the source uses inches.</param>
/// <param name="FractionalInchName">The fractional-inch drill label if applicable.</param>
/// <param name="PercentOfThread">The whole percentage of thread at the drill diameter.</param>
/// <param name="ProbableOversizeInches">The probable mean increase in hole diameter over the drill, if available.</param>
/// <param name="ProbableHoleInches">The probable hole diameter in inches, if available.</param>
/// <param name="ProbableHoleMillimetres">The probable hole diameter in millimetres, if available.</param>
/// <param name="PercentAtProbableHole">The whole percentage of thread at the probable diameter, if available.</param>
/// <param name="IsMarkedOutsideIsoR235">Whether ISO 2306 marks the drill as absent from ISO/R 235.</param>
/// <param name="Editions">The handbook readings that include this drill.</param>
/// <param name="Corrections">The printed values retained in place of the corresponding calculated ones.</param>
public sealed record UnifiedTapDrill(UnifiedTapDrillTable Table, double DiameterMillimetres, double? DiameterInches,
    string? FractionalInchName, int PercentOfThread, double? ProbableOversizeInches, double? ProbableHoleInches,
    double? ProbableHoleMillimetres, int? PercentAtProbableHole, bool IsMarkedOutsideIsoR235,
    UnifiedTapDrillEditions Editions, ImmutableArray<UnifiedTapDrillCorrection> Corrections);

/// <summary>The selected drill for a Unified thread.</summary>
/// <param name="DiameterMillimetres">The selected drill diameter in millimetres.</param>
/// <param name="PublishedDrill">The table entry, if the diameter comes from a published drill.</param>
public readonly record struct UnifiedTapDrillSelection(double DiameterMillimetres, UnifiedTapDrill? PublishedDrill);

/// <summary>Looks up published Unified tap drills and computes drilling ranges.</summary>
public static partial class UnifiedThreadTapDrills
{
    private const double FullThreadFactor = 1.299038;
    private const double MillimetresPerInch = 25.4;
    private const double DrillRangeTolerance = 1e-9;

    private static readonly (uint Size, uint Halves, uint Drill, UnifiedTapDrillQuantity Quantity, uint Printed)[] PrintedValues =
    [
        (1900, 48, 1540, UnifiedTapDrillQuantity.PercentOfThread, 66),
        (2160, 48, 1719, UnifiedTapDrillQuantity.PercentOfThread, 82),
        (990, 96, 810, UnifiedTapDrillQuantity.PercentAtProbableHole, 60),
        (8750, 32, 8125, UnifiedTapDrillQuantity.ProbableOversize, 53),
        (10000, 16, 8594, UnifiedTapDrillQuantity.ProbableOversize, 59),
        (10000, 16, 8750, UnifiedTapDrillQuantity.ProbableOversize, 59),
        (11250, 14, 9688, UnifiedTapDrillQuantity.ProbableOversize, 62),
    ];

    private static readonly (uint Size, uint Halves, uint Drill)[] MissingClass3BHoles = [(4375, 32, 3750), (5000, 24, 4219), (5625, 32, 5000)];

    /// <summary>Gets the listed ISO 2306 and H28 drills for the supplied thread.</summary>
    /// <param name="size">A listed Unified thread size.</param>
    /// <param name="estimateMissingHoles">Whether to calculate hole data for the three H28 entries whose readings omit it.</param>
    /// <returns>ISO 2306 first when available, then H28 by fit class and increasing drill diameter.</returns>
    public static ImmutableArray<UnifiedTapDrill> GetDrills(UnifiedThreadSize size, bool estimateMissingHoles = false)
    {
        var drills = ImmutableArray.CreateBuilder<UnifiedTapDrill>();
        (uint Size, uint Drill)[] isoRows = size.Series switch
        {
            UnifiedThreadSeries.Unc => IsoCoarse,
            UnifiedThreadSeries.Unf => IsoFine,
            _ => [],
        };
        var (_, isoDrill) = Array.Find(isoRows, row => row.Size == size.Nominal.TenThousandths);
        if (isoDrill != 0)
            drills.Add(CreateIsoDrill(size, isoDrill));

        if (HandbookBySize.TryGetValue((size.Nominal.TenThousandths, size.Tpi.Halves), out var row))
        {
            foreach (var (diameter, editions) in row.Classes1BAnd2B)
                drills.Add(CreateHandbookDrill(size, diameter, editions, UnifiedTapDrillTable.HandbookClasses1BAnd2B, estimateMissingHoles));
            foreach (var (diameter, editions) in row.Class3B)
                drills.Add(CreateHandbookDrill(size, diameter, editions, UnifiedTapDrillTable.HandbookClass3B, estimateMissingHoles));
        }
        return drills.ToImmutable();
    }

    /// <summary>Selects the default drill for listed Unified or custom UNS dimensions.</summary>
    /// <remarks>Chooses the H28 class 1B/2B drill closest to 75 percent thread, then an ISO 2306 drill, then the rounded basic minor diameter.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An input dimension or series is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The thread or its rounded drill is nonpositive.</exception>
    /// <exception cref="InvalidOperationException">The size does not belong to the requested series.</exception>
    public static UnifiedTapDrillSelection GetDefaultDrill(double majorDiameterInches, double threadsPerInch, UnifiedThreadSeries series)
    {
        var (basic, listed) = UnifiedThreadGeometry.ResolveCatalogueThread(majorDiameterInches, threadsPerInch, series);
        return SelectDefaultDrill(basic, listed);
    }

    /// <summary>Gets the ordered tap-drill diameter range in millimetres for a Unified thread.</summary>
    /// <remarks>An internal class uses its minor diameter limits. With no class, the ends are the basic minor diameter and the default drill.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An input dimension, series or class is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">An external class was supplied, or the thread or drill geometry is invalid.</exception>
    /// <exception cref="InvalidOperationException">The size does not belong to the requested series.</exception>
    /// <exception cref="KeyNotFoundException">The size does not offer the requested class.</exception>
    public static (double Minimum, double Maximum) GetDrillRange(double majorDiameterInches, double threadsPerInch, UnifiedThreadSeries series,
        UnifiedThreadClass? toleranceClass = null)
    {
        if (toleranceClass is { } specified && UnifiedThreadClasses.GetSide(specified) != ThreadSide.Internal)
            throw new ArgumentException("A tapped hole takes an internal tolerance class.", nameof(toleranceClass));

        var (basic, listed) = UnifiedThreadGeometry.ResolveCatalogueThread(majorDiameterInches, threadsPerInch, series);
        var drill = SelectDefaultDrill(basic, listed);
        if (toleranceClass is { } requested)
        {
            if (listed is { } nominal ? !nominal.GetAvailableClasses().Contains(requested) : requested == UnifiedThreadClass.B1)
                throw new KeyNotFoundException("The Unified size does not offer this internal tolerance class.");
            UnifiedThreadClassLimits limits;
            try
            {
                limits = UnifiedThreadGeometry.GetClassLimits(basic.MajorDiameter, basic.ThreadsPerInch, series, requested);
            }
            catch (Exception error) when (listed is null && (error is ArgumentException or ArithmeticException))
            {
                throw new KeyNotFoundException("The Unified size does not offer this internal tolerance class.", error);
            }
            if (!limits.Limits.TryConvertInchesToMillimetres(out var millimetres))
                throw new ArithmeticException("The Unified class limits could not be converted to millimetres.");
            return (millimetres.Minor.Minimum!.Value, millimetres.Minor.Maximum!.Value);
        }

        var minor = basic.InternalMinorDiameter * MillimetresPerInch;
        return (Math.Min(minor, drill.DiameterMillimetres), Math.Max(minor, drill.DiameterMillimetres));
    }

    /// <summary>Gets the H28 table's probable mean oversize for a drill diameter in inches.</summary>
    /// <returns>The oversize in inches, or null outside the handbook's range.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The drill is nonfinite, nonpositive or greater than 10,000 inches.</exception>
    public static double? GetProbableOversize(double drillDiameterInches)
    {
        if (drillDiameterInches is not (> 0 and <= 10_000))
            throw new ArgumentOutOfRangeException(nameof(drillDiameterInches), drillDiameterInches, "The drill diameter must be above zero and at most 10,000 inches.");
        if (drillDiameterInches < .0465 - DrillRangeTolerance)
            return null;
        foreach (var (maximum, oversize) in OversizeSteps)
        {
            if (drillDiameterInches <= maximum / 10_000.0 + DrillRangeTolerance)
                return oversize / 10_000.0;
        }
        return null;
    }

    /// <summary>Gets the probable hole diameter in inches from the H28 oversize table.</summary>
    /// <returns>The drill plus oversize rounded half up to four places, or null outside the handbook's range.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The drill is nonfinite, nonpositive or greater than 10,000 inches.</exception>
    public static double? GetProbableHole(double drillDiameterInches) => GetProbableOversize(drillDiameterInches) is double oversize
        ? ThreadNumberRounding.RoundHalfUp(drillDiameterInches + oversize, 4)
        : null;

    private static UnifiedTapDrillSelection SelectDefaultDrill(UnifiedThreadBasicDimensions basic, UnifiedThreadSize? size)
    {
        ImmutableArray<UnifiedTapDrill> drills = size is { } listed ? GetDrills(listed) : [];
        var preferred = drills.Where(drill => drill.Table == UnifiedTapDrillTable.HandbookClasses1BAnd2B)
            .MinBy(drill => Math.Abs(drill.PercentOfThread - 75));
        preferred ??= drills.FirstOrDefault(drill => drill.Table == UnifiedTapDrillTable.Iso2306);
        if (preferred is not null)
            return new(preferred.DiameterMillimetres, preferred);

        var rounded = Math.Round(basic.InternalMinorDiameter * MillimetresPerInch * 1000, MidpointRounding.AwayFromZero) / 1000;
        if (rounded <= 0)
            throw new ArgumentException("The tap drill cannot be rounded to a diameter above zero.");
        return new(rounded, null);
    }

    private static UnifiedTapDrill CreateIsoDrill(UnifiedThreadSize size, uint units)
    {
        var diameter = units / 100.0;
        var major = size.Nominal.Number is int number ? .060 + .013 * number : size.Nominal.Inches;
        var ratio = (ToMillimetres(major) - diameter) / (FullThreadFactor * MillimetresPerInch / size.Tpi.Value);
        var marked = size.Series == UnifiedThreadSeries.Unf && size.Nominal.TenThousandths is 8750 or 13750;
        return new(UnifiedTapDrillTable.Iso2306, diameter, null, null, (int)Math.Round(ratio * 100),
            null, null, null, null, marked, UnifiedTapDrillEditions.None, []);
    }

    private static UnifiedTapDrill CreateHandbookDrill(UnifiedThreadSize size, uint units, UnifiedTapDrillEditions editions,
        UnifiedTapDrillTable table, bool estimateMissingHoles)
    {
        var diameter = units / 10_000.0;
        var corrections = ImmutableArray.CreateBuilder<UnifiedTapDrillCorrection>();
        var percent = (int)WithPrintedValue(UnifiedTapDrillQuantity.PercentOfThread, PercentAt(size, diameter));
        double? oversize = null, hole = null, holeMm = null;
        int? holePercent = null;
        var key = (size.Nominal.TenThousandths, size.Tpi.Halves);
        var withinHoleTable = key.CompareTo((11_250U, 32U)) <= 0;
        if (withinHoleTable && (estimateMissingHoles || table != UnifiedTapDrillTable.HandbookClass3B ||
                !MissingClass3BHoles.Contains((key.Item1, key.Item2, units))))
        {
            var (_, step) = Array.Find(OversizeSteps, row => units <= row.MaximumDrill);
            if (step != 0)
            {
                oversize = WithPrintedValue(UnifiedTapDrillQuantity.ProbableOversize, (int)step);
                hole = ThreadNumberRounding.RoundHalfUp(diameter + oversize.Value, 4);
                holeMm = ToMillimetres(hole.Value);
                holePercent = (int)WithPrintedValue(UnifiedTapDrillQuantity.PercentAtProbableHole, PercentAt(size, hole.Value));
            }
        }
        return new(table, ToMillimetres(diameter), diameter, FormatDrillFraction(diameter), percent,
            oversize, hole, holeMm, holePercent, false, editions, corrections.ToImmutable());

        double WithPrintedValue(UnifiedTapDrillQuantity quantity, int computed)
        {
            var scale = quantity == UnifiedTapDrillQuantity.ProbableOversize ? 10_000.0 : 1.0;
            var (_, _, _, _, printed) = Array.Find(PrintedValues, row =>
                row.Size == size.Nominal.TenThousandths && row.Halves == size.Tpi.Halves && row.Drill == units && row.Quantity == quantity);
            if (printed == 0)
                return computed / scale;
            corrections.Add(new(quantity, printed / scale, computed / scale));
            return printed / scale;
        }
    }

    private static int PercentAt(UnifiedThreadSize size, double diameter) =>
        (int)ThreadNumberRounding.RoundHalfUp((size.Nominal.Inches - diameter) / (FullThreadFactor / size.Tpi.Value) * 100.0, 0);

    private static double ToMillimetres(double inches)
    {
        if (!ThreadNumberRounding.TryRoundToEven(inches * MillimetresPerInch, 4, out var millimetres))
            throw new ArithmeticException("The drill diameter could not be converted to millimetres.");
        return millimetres;
    }

    private static string? FormatDrillFraction(double diameter)
    {
        var sixtyFourths = (uint)Math.Round(diameter * 64);
        if (sixtyFourths == 0 || !ThreadNumberRounding.TryRoundToEven(sixtyFourths / 64.0, 4, out var printed) ||
            Math.Abs(printed - diameter) >= .00006)
            return null;

        var (whole, numerator) = uint.DivRem(sixtyFourths, 64);
        if (numerator == 0)
            return whole.ToString(CultureInfo.InvariantCulture);
        uint denominator = 64;
        while (numerator % 2 == 0)
        {
            numerator /= 2;
            denominator /= 2;
        }
        return whole == 0
            ? FormattableString.Invariant($"{numerator}/{denominator}")
            : FormattableString.Invariant($"{whole}-{numerator}/{denominator}");
    }

    private sealed record HandbookRow(uint Size, uint Halves, (uint Diameter, UnifiedTapDrillEditions Editions)[] Classes1BAnd2B,
        (uint Diameter, UnifiedTapDrillEditions Editions)[] Class3B);
}
