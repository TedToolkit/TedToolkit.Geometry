// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the basic dimensions, H28 fits and buttress grooves in solidcore/src/threads.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An H28 inch buttress tolerance class, applicable to either side of the thread.</summary>
public enum ButtressThreadClass
{
    /// <summary>The free class.</summary>
    Class1 = 1,
    /// <summary>The medium class.</summary>
    Class2 = 2,
    /// <summary>The close class.</summary>
    Class3 = 3,
}

/// <summary>The wall condition used to calculate the H28 root limits.</summary>
public enum ButtressThreadWall
{
    /// <summary>Material extends adequately past the root.</summary>
    Adequate,
    /// <summary>The root limits for thin-walled tubing.</summary>
    ThinTubing,
}

/// <summary>Basic form dimensions, expressed in the length unit of the thread.</summary>
/// <param name="MajorDiameter">The nominal major diameter of the external thread.</param>
/// <param name="Pitch">The axial pitch.</param>
/// <param name="PitchDiameter">The basic pitch diameter.</param>
/// <param name="ExternalMinorDiameter">The diameter at the external root.</param>
/// <param name="InternalMinorDiameter">The diameter at the internal crest.</param>
/// <param name="InternalMajorDiameter">The diameter at the internal root when the thread form supplies it.</param>
/// <param name="ThreadHeight">The radial height of the external thread.</param>
public readonly record struct ButtressThreadBasicDimensions(double MajorDiameter, double Pitch, double PitchDiameter,
    double ExternalMinorDiameter, double InternalMinorDiameter, double? InternalMajorDiameter, double ThreadHeight);

/// <summary>How an H28 tolerance or allowance was selected.</summary>
public enum ButtressToleranceSource
{
    /// <summary>The printed value agrees with the formula.</summary>
    Printed,
    /// <summary>The printed value differs by one unit and is retained.</summary>
    KeptAsPrinted,
    /// <summary>The table leaves the cell blank and the formula supplies the value.</summary>
    NotPrinted,
    /// <summary>The printed value is a documented misprint and the formula supplies the value.</summary>
    MisprintNotFollowed,
}

/// <summary>An H28 cell whose printed tolerance differs from the formula.</summary>
/// <param name="Class">The tolerance class of the printed table.</param>
/// <param name="DiameterRange">The zero-based diameter row.</param>
/// <param name="Pitch">The pitch of the column.</param>
/// <param name="PrintedUnits">The printed tolerance in units of 0.0001 inch.</param>
/// <param name="FormulaUnits">The formula result in units of 0.0001 inch.</param>
/// <param name="Reason">The table and the reason the two values differ.</param>
public readonly record struct ButtressPrintedToleranceCell(ButtressThreadClass Class, int DiameterRange, ButtressThreadTpi Pitch,
    int PrintedUnits, int FormulaUnits, string Reason);

/// <summary>The origin of one H28 tolerance value.</summary>
/// <param name="Source">Whether the formula, printed cell or documented exception supplied the value.</param>
/// <param name="Cell">The published cell when it differs from the formula.</param>
/// <param name="IsSuggested">Whether the pitch is suggested for an unprinted cell, when applicable.</param>
public readonly record struct ButtressToleranceOrigin(ButtressToleranceSource Source, ButtressPrintedToleranceCell? Cell = null, bool? IsSuggested = null)
{
    /// <summary>Whether the value is taken from the table.</summary>
    public bool IsFromTable => Source is ButtressToleranceSource.Printed or ButtressToleranceSource.KeptAsPrinted;
}

/// <summary>The H28 tolerances and allowance in inches for one size and class.</summary>
/// <param name="Class">The tolerance class.</param>
/// <param name="DiameterRange">The zero-based diameter row.</param>
/// <param name="Pitch">The preferred pitch of the column.</param>
/// <param name="PitchDiameter">The pitch diameter tolerance for both sides.</param>
/// <param name="Crest">The tolerance at the external major or internal minor diameter.</param>
/// <param name="Allowance">The H28 allowance G applied to the external thread.</param>
/// <param name="PitchOrigin">The origin of the pitch diameter tolerance.</param>
/// <param name="AllowanceOrigin">The origin of the allowance.</param>
public readonly record struct ButtressThreadTolerances(ButtressThreadClass Class, int DiameterRange, ButtressThreadTpi Pitch,
    double PitchDiameter, double Crest, double Allowance, ButtressToleranceOrigin PitchOrigin, ButtressToleranceOrigin AllowanceOrigin)
{
    /// <summary>Whether both the allowance and the pitch diameter tolerance were taken from the handbook tables.</summary>
    public bool IsFromTable => PitchOrigin.IsFromTable && AllowanceOrigin.IsFromTable;
}

/// <summary>H28 size limits in inches for the given side and class, with their supporting tolerances.</summary>
/// <param name="Side">The side of the thread pair.</param>
/// <param name="Diameters">The six major, pitch and minor diameter limits.</param>
/// <param name="Tolerances">The tolerances and allowance used to compute the limits.</param>
public readonly record struct ButtressThreadClassLimits(ThreadSide Side, ThreadSizeLimits Diameters, ButtressThreadTolerances Tolerances);

/// <summary>Evaluates metric and inch buttress form dimensions, H28 tolerance limits and axial cutting grooves.</summary>
public static class ButtressThreadGeometry
{
    private const double InchEngagementFactor = 0.6;
    private const double InchExternalRootFactor = 1.32542;
    private const double InchInternalRootFactor = 0.12542;
    private const double MetricRootDepthFactor = 0.86777;
    private const double MillimetresPerInch = 25.4;

    private static readonly ImmutableArray<(byte First, byte Count)> Class1Printed =
        [(0, 3), (1, 3), (2, 4), (2, 6), (2, 6), (3, 6), (3, 8), (4, 9), (4, 10)];
    private static readonly ushort[][] Crests =
        [[50, 50, 60, 60, 60, 80, 100, 110, 130], [40, 40, 50, 50, 50, 70, 80, 90, 100], [30, 30, 40, 50, 50, 60, 60, 70, 80]];

    private static readonly (ButtressThreadClass Class, int Range, int Quarters, int Printed, string Reason) Misprint =
        (ButtressThreadClass.Class1, 0, 48, 67, "table XIV.4 prints 0.0067 here, which is the class 2 value of the same cell; 1 1/2 times class 2 is 0.0100");

    private static readonly (ButtressThreadClass Class, int Range, int Quarters, int Printed, string Reason)[] Corrections =
    [
        (ButtressThreadClass.Class1, 1, 48, 104, "table XIV.4, over 11/16 to 1 in, 12 threads per inch; the formula gives 0.0103"),
        (ButtressThreadClass.Class1, 1, 40, 111, "table XIV.4, over 11/16 to 1 in, 10 threads per inch; the formula gives 0.0110"),
        (ButtressThreadClass.Class1, 4, 20, 160, "table XIV.4, over 2 1/2 to 4 in, 5 threads per inch; the formula gives 0.0161"),
        (ButtressThreadClass.Class1, 8, 20, 197, "table XIV.4, over 16 to 24 in, 5 threads per inch; the formula gives 0.0198"),
        (ButtressThreadClass.Class2, 8, 32, 115, "table XIV.3, over 16 to 24 in, 8 threads per inch; the formula gives 0.0116"),
        (ButtressThreadClass.Class3, 1, 64, 42, "table XIV.2 (and the allowance of table XIV.5), over 11/16 to 1 in, 16 threads per inch; the formula gives 0.0041"),
        (ButtressThreadClass.Class3, 7, 5, 135, "table XIV.2 (and the allowance of table XIV.5), over 10 to 16 in, 1 1/4 threads per inch; the formula gives 0.0134"),
    ];

    /// <summary>Gets the three H28 classes in order from free to close.</summary>
    public static ImmutableArray<ButtressThreadClass> Classes { get; } = [ButtressThreadClass.Class1, ButtressThreadClass.Class2, ButtressThreadClass.Class3];

    /// <summary>Parses a class number or the words free, medium and close, with an optional class prefix.</summary>
    public static bool TryParseClass(string? name, out ButtressThreadClass toleranceClass)
    {
        var text = name.AsSpan().Trim();
        if (text.StartsWith("class", StringComparison.OrdinalIgnoreCase))
            text = text[5..].TrimStart();
        toleranceClass = text.ToString().ToLowerInvariant() switch
        {
            "1" or "free" => ButtressThreadClass.Class1,
            "2" or "medium" => ButtressThreadClass.Class2,
            "3" or "close" => ButtressThreadClass.Class3,
            _ => default,
        };
        return toleranceClass != default;
    }

    /// <summary>Computes the basic form in inches for a positive diameter and threads-per-inch count up to 1,000.</summary>
    /// <exception cref="ArgumentException">The pitch is too coarse or fine for an ordered, positive form.</exception>
    public static ButtressThreadBasicDimensions GetInchBasicDimensions(double diameterInches, double threadsPerInch)
    {
        CheckPositiveRange(diameterInches, 1000, nameof(diameterInches));
        CheckPositiveRange(threadsPerInch, 1000, nameof(threadsPerInch));
        var pitch = 1 / threadsPerInch;
        return CheckBasic(new(diameterInches, pitch, diameterInches - InchEngagementFactor * pitch,
            diameterInches - InchExternalRootFactor * pitch, diameterInches - 2 * InchEngagementFactor * pitch,
            diameterInches + InchInternalRootFactor * pitch, .66271 * pitch));
    }

    /// <summary>Computes the basic form in millimetres for a positive diameter up to 10,000 mm and a positive pitch.</summary>
    /// <exception cref="ArgumentException">The pitch is too coarse or fine for an ordered, positive form.</exception>
    public static ButtressThreadBasicDimensions GetMetricBasicDimensions(double diameterMillimetres, double pitchMillimetres)
    {
        CheckPositiveRange(diameterMillimetres, 10000, nameof(diameterMillimetres));
        CheckPositiveRange(pitchMillimetres, diameterMillimetres, nameof(pitchMillimetres));
        return CheckBasic(new(diameterMillimetres, pitchMillimetres, diameterMillimetres - .75 * pitchMillimetres,
            diameterMillimetres - 2 * MetricRootDepthFactor * pitchMillimetres, diameterMillimetres - 1.5 * pitchMillimetres,
            null, MetricRootDepthFactor * pitchMillimetres));
    }

    /// <summary>Gets the H28 diameter increment for a zero-based tolerance-table row, in units of 0.00001 inch.</summary>
    public static int GetDiameterIncrement(int diameterRange)
    {
        var bounds = ButtressThreadCatalogue.RangeBounds;
        CheckRangeIndex(diameterRange);
        return RoundRoot(200L * 200 * 200 * (bounds[diameterRange] + bounds[diameterRange + 1]), 32, cubed: true);
    }

    /// <summary>Gets the H28 pitch increment for the given pitch, in units of 0.00001 inch.</summary>
    public static int GetPitchIncrement(ButtressThreadTpi pitch)
    {
        CheckPitch(pitch);
        return RoundRoot(1730L * 1730 * 4, pitch.Quarters, cubed: false);
    }

    /// <summary>Whether the H28 table prints a cell at the class, diameter row and pitch.</summary>
    public static bool IsPrinted(ButtressThreadClass toleranceClass, int diameterRange, ButtressThreadTpi pitch)
    {
        CheckClass(toleranceClass);
        CheckRangeIndex(diameterRange);
        CheckPitch(pitch);
        var windows = toleranceClass == ButtressThreadClass.Class1 ? Class1Printed : ButtressThreadCatalogue.SuggestedPitchWindows;
        return ButtressThreadCatalogue.ContainsPitch(windows[diameterRange], pitch);
    }

    /// <summary>Predicts a pitch diameter tolerance from the two H28 increments in units of 0.0001 inch.</summary>
    public static int PredictPitchTolerance(ButtressThreadClass toleranceClass, int diameterRange, ButtressThreadTpi pitch)
    {
        var (numerator, denominator) = toleranceClass switch
        {
            ButtressThreadClass.Class1 => (3, 2), ButtressThreadClass.Class2 => (1, 1), ButtressThreadClass.Class3 => (2, 3),
            _ => throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The buttress class is unrecognized."),
        };
        return ((GetDiameterIncrement(diameterRange) + GetPitchIncrement(pitch)) * numerator + 5 * denominator) / (10 * denominator);
    }

    /// <summary>Gets the H28 tolerances and allowance in inches for a diameter in the handbook range and an exact preferred pitch.</summary>
    public static ButtressThreadTolerances GetInchTolerances(double diameterInches, double threadsPerInch, ButtressThreadClass toleranceClass)
    {
        if (!double.IsFinite(diameterInches))
            throw new ArgumentOutOfRangeException(nameof(diameterInches), "The diameter must be finite.");
        if (!double.IsFinite(threadsPerInch))
            throw new ArgumentOutOfRangeException(nameof(threadsPerInch), "The threads-per-inch count must be finite.");
        if (!ButtressThreadCatalogue.TryGetInchRange(diameterInches, out var range))
            throw new ArgumentOutOfRangeException(nameof(diameterInches), "The diameter must be in the H28 range from 0.5 to 24 inches.");
        if (!ButtressThreadTpi.TryFromValue(threadsPerInch, out var pitch))
            throw new ArgumentException("The threads-per-inch count must match a preferred H28 pitch.", nameof(threadsPerInch));
        var (value, valueOrigin) = GetCell(toleranceClass, range, pitch);
        var (allowance, allowanceOrigin) = GetCell(ButtressThreadClass.Class3, range, pitch);
        return new(toleranceClass, range, pitch, value / 10000.0, Crests[(int)toleranceClass - 1][range] / 10000.0,
            allowance / 10000.0, valueOrigin, allowanceOrigin);
    }

    /// <summary>Gets all six rounded H28 limits, in inches, for one side and wall condition.</summary>
    /// <exception cref="ArgumentException">The pitch, allowance or tolerances produce an invalid thread form.</exception>
    public static ButtressThreadClassLimits GetInchClassLimits(double diameterInches, double threadsPerInch, ButtressThreadClass toleranceClass,
        ThreadSide side, ButtressThreadWall wall = ButtressThreadWall.Adequate)
    {
        CheckSide(side);
        var tolerance = GetInchTolerances(diameterInches, threadsPerInch, toleranceClass);
        var basic = GetInchBasicDimensions(diameterInches, threadsPerInch);
        var root = basic.Pitch * (wall switch
        {
            ButtressThreadWall.Adequate => .80803,
            ButtressThreadWall.ThinTubing => .72542,
            _ => throw new ArgumentOutOfRangeException(nameof(wall), wall, "The buttress wall condition is unrecognized."),
        });
        var g = tolerance.Allowance;
        var d = basic.MajorDiameter;
        var p = basic.PitchDiameter;
        var diameters = side == ThreadSide.External
            ? new ThreadSizeLimits(RoundLimits(d - g - tolerance.Crest, d - g), RoundLimits(p - g - tolerance.PitchDiameter, p - g),
                RoundLimits(p - g - tolerance.PitchDiameter - root, basic.ExternalMinorDiameter - g))
            : new ThreadSizeLimits(RoundLimits(basic.InternalMajorDiameter!.Value, p + tolerance.PitchDiameter + root),
                RoundLimits(p, p + tolerance.PitchDiameter), RoundLimits(basic.InternalMinorDiameter, basic.InternalMinorDiameter + tolerance.Crest));
        if (diameters.GetIssue() != ThreadSizeLimitIssue.None)
            throw new ArgumentException("The buttress class produces invalid or unordered diameter limits.", nameof(threadsPerInch));
        return new(side, diameters, tolerance);
    }

    /// <summary>Builds a basic or class-modelled inch buttress cutter. Its geometry is in millimetres.</summary>
    public static ThreadGroove GetInchGroove(double diameterInches, double threadsPerInch, ThreadSide side, ButtressThreadClass? toleranceClass = null)
    {
        CheckSide(side);
        var basic = GetInchBasicDimensions(diameterInches, threadsPerInch);
        var groove = BuildGroove(basic, side, 7, 45, MillimetresPerInch);
        if (toleranceClass is null)
            return groove;
        var limits = GetInchClassLimits(diameterInches, threadsPerInch, toleranceClass.Value, side).Diameters;
        if (!groove.TryPlaceParallel(limits, basic.PitchDiameter * MillimetresPerInch, basic.MajorDiameter * MillimetresPerInch,
            basic.InternalMinorDiameter * MillimetresPerInch, MillimetresPerInch, out var modelled))
            throw new ArgumentException("The middle of the buttress class does not form a cutting groove.", nameof(toleranceClass));
        return modelled;
    }

    /// <summary>Builds the basic metric buttress cutter in millimetres.</summary>
    public static ThreadGroove GetMetricGroove(double diameterMillimetres, double pitchMillimetres, ThreadSide side)
    {
        CheckSide(side);
        return BuildGroove(GetMetricBasicDimensions(diameterMillimetres, pitchMillimetres), side, 3, 30, 1);
    }

    private static ThreadGroove BuildGroove(ButtressThreadBasicDimensions basic, ThreadSide side, double pressure, double clearance, double scale)
    {
        var (negative, positive, crest, root) = side == ThreadSide.Internal
            ? (clearance, pressure, basic.InternalMinorDiameter, basic.InternalMajorDiameter ?? basic.MajorDiameter)
            : (pressure, clearance, basic.MajorDiameter, basic.ExternalMinorDiameter);
        var engagement = (basic.MajorDiameter * scale - basic.InternalMinorDiameter * scale) / 2;
        if (!ThreadGroove.TryCreateParallel(side, double.DegreesToRadians(negative), double.DegreesToRadians(positive), crest * scale,
            basic.PitchDiameter * scale, root * scale, engagement, basic.Pitch * scale, out var groove))
            throw new ArgumentException("The basic buttress form has no cuttable groove.");
        return groove;
    }

    private static (int Value, ButtressToleranceOrigin Origin) GetCell(ButtressThreadClass toleranceClass, int range, ButtressThreadTpi pitch)
    {
        var formula = PredictPitchTolerance(toleranceClass, range, pitch);
        if (Matches(Misprint.Class, Misprint.Range, Misprint.Quarters))
            return (formula, new(ButtressToleranceSource.MisprintNotFollowed,
                new ButtressPrintedToleranceCell(toleranceClass, range, pitch, Misprint.Printed, formula, Misprint.Reason)));
        foreach (var entry in Corrections)
        {
            if (Matches(entry.Class, entry.Range, entry.Quarters))
                return (entry.Printed, new(ButtressToleranceSource.KeptAsPrinted,
                    new ButtressPrintedToleranceCell(toleranceClass, range, pitch, entry.Printed, formula, entry.Reason)));
        }
        if (IsPrinted(toleranceClass, range, pitch))
            return (formula, new(ButtressToleranceSource.Printed));
        return (formula, new(ButtressToleranceSource.NotPrinted, IsSuggested: ButtressThreadCatalogue.ContainsPitch(ButtressThreadCatalogue.SuggestedPitchWindows[range], pitch)));

        bool Matches(ButtressThreadClass entryClass, int entryRange, int quarters) =>
            entryClass == toleranceClass && entryRange == range && quarters == pitch.Quarters;
    }

    private static int RoundRoot(long numerator, int denominator, bool cubed)
    {
        // Compare with the half-integer boundary exactly. All H28 increments are below 2,000.
        var scaledNumerator = numerator * (cubed ? 8 : 4);
        var low = 0;
        var high = 2000;
        while (low < high)
        {
            var candidate = (low + high) / 2;
            long odd = 2L * candidate + 1;
            var boundary = odd * odd * (cubed ? odd : 1) * denominator;
            if (boundary < scaledNumerator)
                low = candidate + 1;
            else if (boundary > scaledNumerator)
                high = candidate;
            else
                return candidate + (candidate & 1);
        }
        return low;
    }

    private static ThreadDiameterLimits RoundLimits(double low, double high) =>
        new(ThreadNumberRounding.RoundFourWithEpsilon(low), ThreadNumberRounding.RoundFourWithEpsilon(high));

    private static ButtressThreadBasicDimensions CheckBasic(ButtressThreadBasicDimensions form)
    {
        if (!(form.ExternalMinorDiameter > 0 && form.InternalMinorDiameter > 0))
            throw new ArgumentException("The pitch is too coarse for the diameter.");
        if (!(form.ExternalMinorDiameter < form.PitchDiameter && form.InternalMinorDiameter < form.PitchDiameter &&
              form.PitchDiameter < form.MajorDiameter && (form.InternalMajorDiameter is null || form.InternalMajorDiameter > form.MajorDiameter)))
            throw new ArgumentException("The pitch is too fine for the basic diameters to be ordered.");
        return form;
    }

    private static void CheckPositiveRange(double value, double maximum, string parameter)
    {
        if (!(value > 0 && value <= maximum))
            throw new ArgumentOutOfRangeException(parameter, value, "The dimension must be finite, positive and within the supported range.");
    }

    private static void CheckClass(ButtressThreadClass toleranceClass)
    {
        if (toleranceClass is < ButtressThreadClass.Class1 or > ButtressThreadClass.Class3)
            throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The buttress class is unrecognized.");
    }

    private static void CheckRangeIndex(int diameterRange)
    {
        if ((uint)diameterRange >= (uint)ButtressThreadCatalogue.RangeBounds.Length - 1)
            throw new ArgumentOutOfRangeException(nameof(diameterRange), diameterRange, "The H28 diameter row is unrecognized.");
    }

    private static void CheckPitch(ButtressThreadTpi pitch)
    {
        if (pitch.Index < 0)
            throw new ArgumentOutOfRangeException(nameof(pitch), "The H28 pitch is unrecognized.");
    }

    private static void CheckSide(ThreadSide side)
    {
        if (side is not (ThreadSide.Internal or ThreadSide.External))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
    }
}
