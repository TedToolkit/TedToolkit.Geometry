// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the MIL-S-8879C limit construction in solidcore/src/threads/unj.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A MIL-S-8879C class of fit.</summary>
public enum UnjThreadClass
{
    /// <summary>Class 3A for an external thread.</summary>
    A3,
    /// <summary>Class 3B for an internal thread.</summary>
    B3,
}

/// <summary>A quantity printed in a UNJ specification table.</summary>
public enum UnjThreadQuantity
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
    /// <summary>The lower root radius of an external thread.</summary>
    RootRadiusMinimum,
    /// <summary>The upper root radius of an external thread.</summary>
    RootRadiusMaximum,
}

/// <summary>A specification cell that differs from the calculated limit.</summary>
/// <param name="Quantity">The affected diameter or radius.</param>
/// <param name="Printed">The specification's printed value in inches.</param>
/// <param name="Construction">The calculated value in inches.</param>
public readonly record struct UnjThreadLimitNote(UnjThreadQuantity Quantity, decimal Printed, decimal Construction);

/// <summary>UNJ class limits in inches and the Unified engagement rule used to compute them.</summary>
/// <param name="ToleranceClass">The MIL-S-8879C fit class.</param>
/// <param name="Side">The thread side associated with the class.</param>
/// <param name="Allowance">The external allowance, or null for an internal thread.</param>
/// <param name="PitchTolerance">The pitch diameter tolerance.</param>
/// <param name="Limits">The diameter limits. Class 3B leaves the upper major diameter open.</param>
/// <param name="ExternalRootRadii">The root radii interval of class 3A.</param>
/// <param name="Engagement">The tolerance basis inherited from the Unified series.</param>
/// <param name="RetainedValues">Specification values used in the result that differ from the construction.</param>
/// <param name="Misprints">Specification values excluded from the result.</param>
/// <param name="IsSpecificationRow">Whether the requested tolerance series and numeric size select a published UNJ row.</param>
public sealed record UnjThreadClassLimits(UnjThreadClass ToleranceClass, ThreadSide Side, double? Allowance,
    double PitchTolerance, ThreadSizeLimits Limits, (double Minimum, double Maximum)? ExternalRootRadii,
    UnifiedThreadEngagement Engagement, ImmutableArray<UnjThreadLimitNote> RetainedValues,
    ImmutableArray<UnjThreadLimitNote> Misprints, bool IsSpecificationRow);

public static partial class UnjThreadGeometry
{
    private static readonly (uint Size, ushort Tpi, UnjThreadClass Class, UnjThreadQuantity Quantity, decimal Printed)[] RetainedCells =
    [
        (17500, 8, UnjThreadClass.A3, UnjThreadQuantity.PitchMinimum, 1.6632m),
        (9375, 12, UnjThreadClass.A3, UnjThreadQuantity.PitchMinimum, .8793m),
        (21250, 16, UnjThreadClass.A3, UnjThreadQuantity.PitchMinimum, 2.0803m),
        (22500, 16, UnjThreadClass.A3, UnjThreadQuantity.PitchMinimum, 2.2053m),
        (3125, 32, UnjThreadClass.B3, UnjThreadQuantity.MinorMinimum, .2820m),
        (3125, 32, UnjThreadClass.B3, UnjThreadQuantity.MinorMaximum, .2880m),
        (3750, 24, UnjThreadClass.B3, UnjThreadQuantity.MinorMaximum, .3418m),
    ];

    private static readonly (uint Size, ushort Tpi, UnjThreadClass Class, UnjThreadLimitNote Note)[] MisprintedCells =
    [
        (1900, 24, UnjThreadClass.B3, new(UnjThreadQuantity.PitchMaximum, .11661m, .1661m)),
        (11250, 7, UnjThreadClass.B3, new(UnjThreadQuantity.PitchMaximum, .0393m, 1.0393m)),
        (12500, 7, UnjThreadClass.B3, new(UnjThreadQuantity.MajorMinimum, 1.12500m, 1.2500m)),
        (25000, 4, UnjThreadClass.A3, new(UnjThreadQuantity.RootRadiusMaximum, .0401m, .0451m)),
        (27500, 4, UnjThreadClass.A3, new(UnjThreadQuantity.RootRadiusMaximum, .0401m, .0451m)),
        (10000, 12, UnjThreadClass.B3, new(UnjThreadQuantity.MinorMaximum, .9298m, .9289m)),
        (6875, 24, UnjThreadClass.B3, new(UnjThreadQuantity.MinorMaximum, .6547m, .6527m)),
        (11250, 8, UnjThreadClass.A3, new(UnjThreadQuantity.MinorMinimum, .9661m, .9679m)),
        (11875, 8, UnjThreadClass.A3, new(UnjThreadQuantity.MinorMaximum, .0432m, 1.0432m)),
        (33750, 8, UnjThreadClass.A3, new(UnjThreadQuantity.MinorMinimum, 3.21765m, 3.2165m)),
    ];

    /// <summary>Computes MIL-S-8879C limits for a listed or custom UNJ thread in inches.</summary>
    /// <param name="majorDiameter">The nominal major diameter in inches.</param>
    /// <param name="threadsPerInch">The number of threads per inch.</param>
    /// <param name="toleranceSeries">The Unified series that supplies the engagement and class 2A baseline tolerance.</param>
    /// <param name="toleranceClass">The class 3A or 3B fit.</param>
    /// <param name="useSpecificationValues">Whether to use the specification's retained values for matching rows.</param>
    /// <exception cref="ArgumentOutOfRangeException">A dimension, Unified series or fit class is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The basic or rounded limits do not describe a valid thread.</exception>
    public static UnjThreadClassLimits GetClassLimits(double majorDiameter, double threadsPerInch, UnifiedThreadSeries toleranceSeries,
        UnjThreadClass toleranceClass, bool useSpecificationValues = true)
    {
        var basic = GetBasicDimensions(majorDiameter, threadsPerInch);
        var isExternal = toleranceClass switch
        {
            UnjThreadClass.A3 => true,
            UnjThreadClass.B3 => false,
            _ => throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The UNJ tolerance class is unrecognized."),
        };
        var toleranceBase = UnifiedThreadGeometry.GetClass2APitchTolerance(majorDiameter, threadsPerInch, toleranceSeries);
        var tolerance = decimal.Round(toleranceBase * (isExternal ? .75m : .975m), 4);
        var engagement = UnifiedThreadGeometry.GetEngagement(majorDiameter, threadsPerInch, toleranceSeries);

        var diameter = UnifiedThreadGeometry.RoundExactly(majorDiameter);
        var threadCount = UnifiedThreadGeometry.RoundExactly(threadsPerInch);
        decimal Column(decimal factor, int places) => decimal.Round(factor / threadCount, places);
        var pitchBase = decimal.Round(diameter - Column(.649519m, 6), 4);
        var pitch = basic.Pitch;
        decimal?[] limits;
        if (isExternal)
        {
            var majorTolerance = UnifiedThreadGeometry.RoundExactly(.060 * Math.Pow(pitch, 2.0 / 3), 4);
            var pitchMinimum = pitchBase - tolerance;
            var rootMaximum = decimal.Round(threadsPerInch == 12 ? .01503m : Column(.18042m, 5), 4);
            limits =
            [
                diameter, diameter - majorTolerance, pitchBase, pitchMinimum,
                decimal.Round(pitchBase - Column(.50518m, 5), 4), decimal.Round(pitchMinimum - Column(.56580m, 5), 4),
                Column(.15011m, 4), rootMaximum,
            ];
        }
        else
        {
            var minorBase = decimal.Ceiling((diameter - Column(.97428m, 5)) * 10_000m) / 10_000m;
            var minorTolerance = UnifiedThreadGeometry.RoundExactly(threadsPerInch <= 12 ? .120 * pitch :
                Math.Clamp(.05 * Math.Pow(pitch, 2.0 / 3) + .03 * pitch / majorDiameter - .002, .135315 * pitch, .259809 * pitch));
            limits =
            [
                null, diameter, pitchBase + tolerance, pitchBase, decimal.Round(minorBase + minorTolerance, 4), minorBase, null, null,
            ];
        }

        var retained = ImmutableArray.CreateBuilder<UnjThreadLimitNote>();
        ImmutableArray<UnjThreadLimitNote> misprints = [];
        var isSpecificationRow = useSpecificationValues && UnjThreadCatalogue.TryFind(majorDiameter, threadsPerInch, out var size) &&
            size.UnifiedSize.Series == toleranceSeries;
        if (isSpecificationRow)
        {
            bool Matches(uint units, ushort tpi) => tpi == threadsPerInch &&
                Math.Abs(new UnifiedThreadNominalSize(units).Inches - majorDiameter) < 1e-9;
            foreach (var cell in RetainedCells)
            {
                if (cell.Class == toleranceClass && Matches(cell.Size, cell.Tpi))
                {
                    var index = (int)cell.Quantity;
                    retained.Add(new(cell.Quantity, cell.Printed, limits[index]!.Value));
                    limits[index] = cell.Printed;
                }
            }
            misprints = [.. MisprintedCells.Where(cell => cell.Class == toleranceClass && Matches(cell.Size, cell.Tpi)).Select(cell => cell.Note)];
        }

        decimal? At(UnjThreadQuantity quantity) => limits[(int)quantity];
        if (At(UnjThreadQuantity.MinorMinimum) is not > 0)
            throw new ArgumentException("The pitch is too coarse for the diameter: the smallest minor diameter would not be positive.", nameof(threadsPerInch));
        var diameterLimits = new ThreadSizeLimits(
            new((double?)At(UnjThreadQuantity.MajorMinimum), (double?)At(UnjThreadQuantity.MajorMaximum)),
            new((double?)At(UnjThreadQuantity.PitchMinimum), (double?)At(UnjThreadQuantity.PitchMaximum)),
            new((double?)At(UnjThreadQuantity.MinorMinimum), (double?)At(UnjThreadQuantity.MinorMaximum)));
        var issue = diameterLimits.GetIssue();
        if (issue != ThreadSizeLimitIssue.None)
            throw new ArgumentException($"The rounded UNJ thread limits cannot describe a valid thread ({issue}).", nameof(threadsPerInch));
        if (retained.Count > 0)
            tolerance = At(UnjThreadQuantity.PitchMaximum)!.Value - At(UnjThreadQuantity.PitchMinimum)!.Value;
        (double Minimum, double Maximum)? radii = isExternal
            ? ((double)At(UnjThreadQuantity.RootRadiusMinimum)!.Value, (double)At(UnjThreadQuantity.RootRadiusMaximum)!.Value)
            : null;
        return new(toleranceClass, isExternal ? ThreadSide.External : ThreadSide.Internal, isExternal ? 0 : null,
            (double)tolerance, diameterLimits, radii, engagement, retained.ToImmutable(), misprints, isSpecificationRow);
    }
}
