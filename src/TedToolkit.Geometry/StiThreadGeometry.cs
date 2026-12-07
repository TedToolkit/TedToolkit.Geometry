// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the MS33537E inch tapped-hole construction in solidcore/src/threads/sti.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An MS33537E fit class for a screw-thread insert hole.</summary>
public enum StiThreadClass
{
    /// <summary>Internal class 2B.</summary>
    B2,
    /// <summary>Internal class 3B.</summary>
    B3,
}

/// <summary>A diameter limit in a screw-thread insert hole.</summary>
public enum StiThreadQuantity
{
    /// <summary>The upper major diameter.</summary>
    MajorMaximum,
    /// <summary>The lower major diameter.</summary>
    MajorMinimum,
    /// <summary>The upper pitch diameter.</summary>
    PitchMaximum,
    /// <summary>The lower pitch diameter.</summary>
    PitchMinimum,
    /// <summary>The upper minor diameter.</summary>
    MinorMaximum,
    /// <summary>The lower minor diameter.</summary>
    MinorMinimum,
}

/// <summary>An MS33537E cell retained as published in inches.</summary>
/// <param name="Quantity">The affected diameter limit.</param>
/// <param name="PrintedValue">The published value.</param>
/// <param name="Construction">The calculated value.</param>
public readonly record struct StiThreadLimitCorrection(StiThreadQuantity Quantity, double PrintedValue, double Construction);

/// <summary>The complete diameter bounds for an inch screw-thread insert hole.</summary>
/// <param name="ToleranceClass">The internal fit class.</param>
/// <param name="Diameters">The major, pitch and minor diameter bounds, in inches.</param>
/// <param name="ScrewPitchTolerance">The underlying Unified screw's pitch tolerance.</param>
/// <param name="PitchToleranceDeduction">The deduction from the screw's pitch tolerance.</param>
/// <param name="MinorTolerance">The amount added to the minimum minor diameter in the construction.</param>
/// <param name="Corrections">The published diameter limits used in place of the corresponding construction values.</param>
/// <param name="IsSpecificationRow">Whether the result uses a listed size and its MS33537E values.</param>
public sealed record StiThreadClassLimits(StiThreadClass ToleranceClass, ThreadSizeLimits Diameters, double ScrewPitchTolerance,
    double PitchToleranceDeduction, double MinorTolerance, ImmutableArray<StiThreadLimitCorrection> Corrections, bool IsSpecificationRow);

/// <summary>Computes the geometry of tapped holes for screw-thread inserts.</summary>
public static partial class StiThreadGeometry
{
    private static readonly double[] StandardScrewDiameters =
    [
        .. new int[] { 0, 1, 2, 3, 4, 5, 6, 8, 10, 12 }.Select(number => UnifiedThreadNominalSize.FromNumber(number).Inches),
        .. Enumerable.Range(4, 93).Select(sixteenths => sixteenths / 16.0),
    ];

    private static readonly (uint Nominal, ushort Tpi, StiThreadClass? Class, StiThreadQuantity Quantity, double Value)[] RetainedCells =
    [
        (1640, 36, StiThreadClass.B2, StiThreadQuantity.MajorMaximum, .2069),
        (1640, 36, StiThreadClass.B3, StiThreadQuantity.MajorMaximum, .2060),
        (2500, 20, null, StiThreadQuantity.MinorMinimum, .2609),
        (2500, 20, StiThreadClass.B3, StiThreadQuantity.MajorMaximum, .3249),
        (2500, 28, StiThreadClass.B3, StiThreadQuantity.MajorMaximum, .3039),
        (8750, 9, StiThreadClass.B3, StiThreadQuantity.MinorMaximum, .9119),
        (13750, 6, StiThreadClass.B2, StiThreadQuantity.MajorMaximum, 1.6248),
    ];

    /// <summary>Computes class 2B or 3B hole limits from the nominal inch diameter and thread count of the screw.</summary>
    /// <param name="nominalDiameter">The screw's nominal major diameter in inches.</param>
    /// <param name="threadsPerInch">The screw's thread count per inch.</param>
    /// <param name="toleranceClass">The internal fit class.</param>
    /// <param name="useSpecificationValues">Whether to retain the published exceptions for matching sizes.</param>
    /// <exception cref="ArgumentOutOfRangeException">A screw dimension or fit class is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The screw geometry is invalid, or the rounded hole limits cannot describe a valid thread.</exception>
    public static StiThreadClassLimits GetInchClassLimits(double nominalDiameter, double threadsPerInch, StiThreadClass toleranceClass,
        bool useSpecificationValues = true)
    {
        if (!UnifiedThreadGeometry.IsSupportedDimension(nominalDiameter))
            throw new ArgumentOutOfRangeException(nameof(nominalDiameter), nominalDiameter, "The screw diameter must be above zero and at most 1,000 inches.");
        if (!UnifiedThreadGeometry.IsSupportedDimension(threadsPerInch))
            throw new ArgumentOutOfRangeException(nameof(threadsPerInch), threadsPerInch, "The thread count must be above zero and at most 1,000 per inch.");
        if (toleranceClass is not (StiThreadClass.B2 or StiThreadClass.B3))
            throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The STI tolerance class is unrecognized.");
        var screwSeries = UnifiedThreadCatalogue.TryFind(nominalDiameter, threadsPerInch, out var screw)
            ? screw.Series
            : UnifiedThreadSeries.Uns;
        var unifiedClass = toleranceClass == StiThreadClass.B2 ? UnifiedThreadClass.B2 : UnifiedThreadClass.B3;
        var screwTolerance = UnifiedThreadGeometry.GetClassLimits(nominalDiameter, threadsPerInch, screwSeries, unifiedClass).PitchTolerance;
        var pitch = 1 / threadsPerInch;
        var minimumPitch = Round4(Round4(nominalDiameter - .649519 * pitch) + 1.299038 * pitch);
        var minimumMinor = Round4(minimumPitch - .433013 * pitch);
        var minimumMajor = Round4(minimumPitch + .649519 * pitch);
        var deduction = threadsPerInch >= 36 ? .0008 : threadsPerInch >= 32 ? .0009 : .0010;
        var maximumPitch = Round4(minimumPitch + screwTolerance - deduction);
        if (maximumPitch <= minimumPitch)
            throw new ArgumentException("The screw's pitch tolerance is not larger than the sheet's deduction.", nameof(threadsPerInch));

        var increasedSize = nominalDiameter + 1.299038 * pitch;
        var nearest = StandardScrewDiameters.MinBy(size => Math.Abs(size - increasedSize));
        var minorTolerance = CalculateMinorTolerance(nearest, pitch, threadsPerInch, toleranceClass);
        if (minorTolerance <= 0)
            throw new ArgumentException("The minor diameter tolerance would not be above zero.", nameof(threadsPerInch));
        var maximumMinor = Round4(minimumMinor + minorTolerance);
        var maximumMajor = Round4(maximumPitch + .793857 * pitch);

        double[] values = [maximumMajor, minimumMajor, maximumPitch, minimumPitch, maximumMinor, minimumMinor];
        var corrections = ImmutableArray.CreateBuilder<StiThreadLimitCorrection>();
        if (useSpecificationValues)
        {
            foreach (var cell in RetainedCells)
            {
                if (threadsPerInch != cell.Tpi || (cell.Class is { } match && match != toleranceClass) ||
                    !SameColumn(cell.Nominal / 10_000.0, nominalDiameter))
                    continue;
                var i = (int)cell.Quantity;
                corrections.Add(new(cell.Quantity, cell.Value, values[i]));
                values[i] = cell.Value;
            }
        }

        double At(StiThreadQuantity quantity) => values[(int)quantity];
        var limits = new ThreadSizeLimits(new(At(StiThreadQuantity.MajorMinimum), At(StiThreadQuantity.MajorMaximum)),
            new(At(StiThreadQuantity.PitchMinimum), At(StiThreadQuantity.PitchMaximum)),
            new(At(StiThreadQuantity.MinorMinimum), At(StiThreadQuantity.MinorMaximum)));
        var issue = limits.GetIssue();
        if (issue != ThreadSizeLimitIssue.None)
            throw new ArgumentException($"The rounded STI hole limits cannot describe a valid thread ({issue}).", nameof(threadsPerInch));

        var isSpecificationRow = useSpecificationValues && StiThreadCatalogue.TryFindInch(nominalDiameter, threadsPerInch, out var size) &&
            SameColumn(size.NominalDiameter, nominalDiameter);
        return new(toleranceClass, limits, screwTolerance, deduction, minorTolerance, corrections.ToImmutable(), isSpecificationRow);
    }

    private static double CalculateMinorTolerance(double nominalDiameter, double pitch, double tpi, StiThreadClass toleranceClass)
    {
        if (toleranceClass == StiThreadClass.B2 && nominalDiameter >= .25)
        {
            return tpi switch
            {
                12 => .0180,
                7 => .0275,
                _ => .25 * pitch - .4 * pitch * pitch,
            };
        }
        var small = .05 * Math.Pow(pitch, 2.0 / 3) + .03 * pitch / nominalDiameter - .002;
        var lower = tpi >= 13 ? .23 * pitch - 1.5 * pitch * pitch : .120 * pitch;
        return Math.Max(Math.Min(small, .394 * pitch), lower);
    }

    private static bool SameColumn(double column, double diameter) => Math.Abs(column - diameter) < 1e-9;

    private static double Round4(double value) => ThreadNumberRounding.RoundFourWithEpsilon(value);
}
