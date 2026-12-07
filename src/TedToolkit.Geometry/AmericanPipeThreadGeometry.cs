// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the pipe gauge, profile and form rules in solidcore/src/threads/pipe/american.rs.

namespace TedToolkit.Geometry;

/// <summary>The H28 basic dimensions of a tapered pipe thread in inches.</summary>
/// <param name="OutsideDiameter">The pipe outside diameter D.</param>
/// <param name="ThreadsPerInch">The number of threads per inch.</param>
/// <param name="HandTightEngagement">The hand-tight engagement length L1.</param>
/// <param name="PitchDiameterAtSmallEnd">The printed E0 pitch diameter.</param>
/// <param name="PitchDiameterAtGauge">The printed E1 pitch diameter at the hand-tight gauge plane.</param>
/// <param name="PitchDiameterAtEffectiveEnd">The printed E2 pitch diameter at the end of the effective thread.</param>
/// <param name="EffectiveThreadLength">The printed effective thread length L2.</param>
/// <param name="ThreadHeight">The basic thread height, 0.8 times the pitch.</param>
/// <param name="UnroundedPitchDiameterAtSmallEnd">The E0 pitch diameter before table rounding.</param>
/// <param name="UnroundedPitchDiameterAtGauge">The E1 pitch diameter before table rounding.</param>
/// <param name="UnroundedPitchDiameterAtEffectiveEnd">The E2 pitch diameter before table rounding.</param>
/// <param name="UnroundedEffectiveThreadLength">The L2 effective thread length before table rounding.</param>
public readonly record struct AmericanPipeThreadBasicDimensions(double OutsideDiameter, double ThreadsPerInch, double HandTightEngagement,
    double PitchDiameterAtSmallEnd, double PitchDiameterAtGauge, double PitchDiameterAtEffectiveEnd, double EffectiveThreadLength, double ThreadHeight,
    double UnroundedPitchDiameterAtSmallEnd, double UnroundedPitchDiameterAtGauge, double UnroundedPitchDiameterAtEffectiveEnd, double UnroundedEffectiveThreadLength);

/// <summary>The two planes at which an H28 workpiece is gauged.</summary>
public enum AmericanPipeGaugePlane
{
    /// <summary>The external thread's small end, gauged with a ring.</summary>
    EndOfPipe,
    /// <summary>The end of the fitting or its chamfer bottom, gauged with a plug.</summary>
    EndOfFitting,
}

/// <summary>The angle to which the H28 pipe form tolerance applies.</summary>
public enum PipeThreadAngleReference
{
    /// <summary>The included 60-degree NPT angle.</summary>
    Angle60,
    /// <summary>The 30-degree NPTF half angle.</summary>
    HalfAngle30,
}

/// <summary>An inclusive range of a pipe form dimension.</summary>
/// <param name="Minimum">The lowest value.</param>
/// <param name="Maximum">The highest value.</param>
public readonly record struct PipeFormRange(double Minimum, double Maximum);

/// <summary>The limits on an NPT or NPTF thread form, in inches except where the property names indicate otherwise.</summary>
/// <param name="TaperInchesPerFoot">The minimum and maximum taper on the pitch line.</param>
/// <param name="ThreadHeight">The range of radial thread heights.</param>
/// <param name="CrestTruncation">The range of radial crest truncations.</param>
/// <param name="RootTruncation">The range of radial root truncations.</param>
/// <param name="CrestFlat">The range of axial crest flat widths.</param>
/// <param name="RootFlat">The range of axial root flat widths.</param>
/// <param name="LeadTolerance">The allowable lead error over the effective thread length.</param>
/// <param name="AngleToleranceDegrees">The allowable angular error in degrees.</param>
/// <param name="AngleReference">The angle to which the angular error applies.</param>
/// <param name="PredictedMaximumHeight">The rule value of a maximum height which the source instead takes from the printed table.</param>
public readonly record struct AmericanPipeThreadFormLimits(PipeFormRange TaperInchesPerFoot, PipeFormRange ThreadHeight,
    PipeFormRange CrestTruncation, PipeFormRange RootTruncation, PipeFormRange CrestFlat, PipeFormRange RootFlat,
    double LeadTolerance, double AngleToleranceDegrees, PipeThreadAngleReference AngleReference, double? PredictedMaximumHeight = null);

/// <summary>The H28 gauge and form tolerance of an NPT or NPTF thread, with equivalent pitch diameters in inches.</summary>
/// <param name="Side">The side measured by the gauge.</param>
/// <param name="Plane">The reference plane of the gauge.</param>
/// <param name="ToleranceTurns">The number of turns either side of the basic gauge position.</param>
/// <param name="BasicPitchDiameter">The printed pitch diameter at the gauge plane.</param>
/// <param name="EquivalentPitchDiameter">The equivalent pitch diameter range at basic taper, lead and form.</param>
/// <param name="BasicTaperInchesPerFoot">The basic change of diameter in inches per foot.</param>
/// <param name="Form">The form limits at this pitch.</param>
public readonly record struct AmericanPipeThreadGauge(ThreadSide Side, AmericanPipeGaugePlane Plane, byte ToleranceTurns,
    double BasicPitchDiameter, PipeFormRange EquivalentPitchDiameter, double BasicTaperInchesPerFoot, AmericanPipeThreadFormLimits Form);

/// <summary>Evaluates the H28 common pipe profile and the NPT and NPTF taper tolerances.</summary>
public static partial class AmericanPipeThreadGeometry
{
    private const double MillimetresPerInch = 25.4;
    private const double BasicTaperInchesPerFoot = .75;

    private static readonly ThreadFraction NominalTaper = new(1, 16);
    private static readonly ThreadFraction HeightFactor = new(4, 5);
    private static readonly ThreadFraction SharpHeightFactor = new(866025, 1000000);

    /// <summary>Evaluates the H28 basic profile of a listed nominal NPT size.</summary>
    public static AmericanPipeThreadBasicDimensions GetNptBasicDimensions(PipeNominalSize size) => GetListedDimensions(size).ToPublic();

    /// <summary>Evaluates the H28 profile using an outside diameter and hand-tight engagement in inches, and a threads-per-inch count.</summary>
    /// <exception cref="ArgumentException">The pitch is too coarse to leave a positive pitch diameter at the small end.</exception>
    public static AmericanPipeThreadBasicDimensions GetTaperBasicDimensions(double outsideDiameterInches, double threadsPerInch, double handTightEngagementInches)
    {
        CheckContinuousInput(outsideDiameterInches, nameof(outsideDiameterInches));
        CheckContinuousInput(threadsPerInch, nameof(threadsPerInch));
        CheckContinuousInput(handTightEngagementInches, nameof(handTightEngagementInches));
        var exact = BuildDimensions(ThreadFraction.FromPositiveDouble(outsideDiameterInches), ThreadFraction.FromPositiveDouble(threadsPerInch),
            ThreadFraction.FromPositiveDouble(handTightEngagementInches));
        if (!exact.E0.IsPositive)
            throw new ArgumentException("The pitch leaves a nonpositive pitch diameter at the small end.", nameof(threadsPerInch));
        return exact.ToPublic();
    }

    /// <summary>Gets the NPT or NPTF form limits of a pitch in exact half threads per inch.</summary>
    public static AmericanPipeThreadFormLimits GetFormLimits(AmericanPipeThreadSeries series, uint threadsPerInchHalves) => series switch
    {
        AmericanPipeThreadSeries.Npt => GetNptForm(threadsPerInchHalves),
        AmericanPipeThreadSeries.Nptf => GetNptfForm(threadsPerInchHalves),
        _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The American taper thread series is unrecognized."),
    };

    internal static AmericanPipeThreadGauge GetGauge(AmericanPipeThreadSize thread, ThreadSide side)
    {
        CheckSide(side);
        if (!thread.IsTapered)
            throw new ArgumentException("The parallel pipe thread has limits of size.", nameof(thread));
        var basic = GetListedDimensions(thread.NominalSize);
        var external = side == ThreadSide.External;
        var printed = (external ? basic.E0 : basic.E1).Round(5);
        var turn = NominalTaper / basic.ThreadsPerInch;
        return new(side, external ? AmericanPipeGaugePlane.EndOfPipe : AmericanPipeGaugePlane.EndOfFitting, 1,
            printed.ToCheckedDouble(), new(Round(printed - turn, 5), Round(printed + turn, 5)), BasicTaperInchesPerFoot,
            GetFormLimits(thread.Series, thread.ThreadsPerInchHalves));
    }

    internal static ThreadGroove GetGroove(AmericanPipeThreadSize thread, ThreadSide side, AmericanPipeThreadClass? toleranceClass = null)
    {
        if (!thread.IsInAggregateCatalogue)
            throw new KeyNotFoundException("The aggregate thread catalogue has no cutter for this American pipe series.");
        CheckSide(side);
        var basic = thread.GetBasicDimensions();
        var major = (basic.PitchDiameterAtGauge + basic.ThreadHeight) * MillimetresPerInch;
        var minor = (basic.PitchDiameterAtGauge - basic.ThreadHeight) * MillimetresPerInch;
        var (crest, root) = side == ThreadSide.External ? (major, minor) : (minor, major);
        var flank = double.DegreesToRadians(30);
        var pitchDiameter = basic.PitchDiameterAtGauge * MillimetresPerInch;
        if (!ThreadGroove.TryCreateParallel(side, flank, flank, crest, pitchDiameter, root,
            (major - minor) / 2, 1 / basic.ThreadsPerInch * MillimetresPerInch, out var groove))
            throw new ArgumentException("The American pipe form has no cuttable groove.");
        if (toleranceClass is { } selected)
        {
            var fit = GetClassLimits(thread, selected);
            if (fit.Side != side)
                throw new ArgumentException("The tolerance is for the other side of the pipe thread.", nameof(toleranceClass));
            if (!groove.TryPlaceParallel(fit.Diameters, pitchDiameter, major, minor, MillimetresPerInch, out var modelled))
                throw new ArgumentException("The middle of the pipe thread tolerance has no cuttable groove.", nameof(toleranceClass));
            return modelled;
        }
        return thread.IsTapered
            ? groove with { TaperOnDiameter = 1.0 / 16, GaugeLength = basic.HandTightEngagement * MillimetresPerInch, ThreadLength = basic.EffectiveThreadLength * MillimetresPerInch }
            : groove;
    }

    internal static AmericanPipeExactDimensions GetListedDimensions(PipeNominalSize size)
    {
        if (!AmericanPipeThreadCatalogue.TryGetInputs(size, out var outside, out var handTight))
            throw new KeyNotFoundException("The nominal pipe size is absent from the NPT basic dimension table.");
        return BuildDimensions(new(outside, 10000), new(AmericanPipeThreadCatalogue.GetThreadsPerInchHalves(size), 2), new(handTight, 10000));
    }

    private static AmericanPipeExactDimensions BuildDimensions(ThreadFraction outside, ThreadFraction threads, ThreadFraction handTight)
    {
        var e0 = outside - (new ThreadFraction(5, 100) * outside + new ThreadFraction(11, 10)) / threads;
        var length = (HeightFactor * outside + new ThreadFraction(68, 10)) / threads;
        return new(outside, threads, handTight, e0, e0 + handTight * NominalTaper, e0 + length * NominalTaper, length, HeightFactor / threads);
    }

    private static AmericanPipeThreadFormLimits GetNptForm(uint halves)
    {
        var (factor, angleTenths) = halves switch
        {
            54 => (96, 25), 36 => (88, 20), 28 => (78, 20), 23 => (73, 15), 16 => (62, 15),
            _ => throw new KeyNotFoundException("The H28 taper table does not list this pitch."),
        };
        var p = new ThreadFraction(2, halves);
        var minimumTruncation = new ThreadFraction(33, 1000);
        var maximumTruncation = new ThreadFraction(factor, 1000);
        var two = new ThreadFraction(2, 1);
        var divisor = new ThreadFraction(1732051, 1000000);
        var truncated = new PipeFormRange(Round(minimumTruncation * p, 4), Round(maximumTruncation * p, 4));
        var flats = new PipeFormRange(Round((minimumTruncation * two / divisor).Round(3) * p, 4),
            Round((maximumTruncation * two / divisor).Round(3) * p, 4));
        var minimumHeight = Round((new ThreadFraction(866, 1000) - two * maximumTruncation) * p, 5);
        return new(new(.6875, .875), new(minimumHeight, Round(HeightFactor * p, 5)), truncated, truncated, flats, flats,
            .003, angleTenths / 10.0, PipeThreadAngleReference.Angle60);
    }

    private static AmericanPipeThreadFormLimits GetNptfForm(uint halves)
    {
        var (crest, rootTolerance, leastHeight, lead, angle) = halves switch
        {
            54 => (2, 2, 2426, 10, 100), 36 => (3, 2, 3856, 15, 100), 28 => (3, 2, 5236, 20, 100),
            23 => (4, 3, 6313, 25, 75), 16 => (6, 3, 9275, 40, 75),
            _ => throw new KeyNotFoundException("The H28 dryseal table does not list this pitch."),
        };
        var threads = new ThreadFraction(halves, 2);
        var p = new ThreadFraction(2, halves);
        var crestMinimum = new ThreadFraction(crest, 1000);
        var crestMaximum = new ThreadFraction(crest + 2, 1000);
        var rootMinimum = crestMaximum;
        var rootMaximum = new ThreadFraction(crest + 2 + rootTolerance, 1000);
        var crestFactor = (crestMinimum * SharpHeightFactor * threads).Round(3);
        var rootFactor = (rootMinimum * SharpHeightFactor * threads).Round(3);
        var predicted = Round((SharpHeightFactor - crestFactor - rootFactor) * p, 5);
        var exception = halves == 28;
        return new(new(.6875, .8125), new(leastHeight / 100000.0, exception ? .055 : predicted),
            new(Round(crestMinimum * SharpHeightFactor, 4), Round(crestMaximum * SharpHeightFactor, 4)),
            new(Round(rootMinimum * SharpHeightFactor, 4), Round(rootMaximum * SharpHeightFactor, 4)),
            new(crestMinimum.ToCheckedDouble(), crestMaximum.ToCheckedDouble()), new(rootMinimum.ToCheckedDouble(), rootMaximum.ToCheckedDouble()),
            lead / 10000.0, angle / 100.0, PipeThreadAngleReference.HalfAngle30, exception ? predicted : null);
    }

    private static double Round(ThreadFraction value, int places) => value.Round(places).ToCheckedDouble();

    private static void CheckContinuousInput(double value, string parameter)
    {
        if (value is not (> 0 and <= 1000))
            throw new ArgumentOutOfRangeException(parameter, value, "The American pipe input must be finite, positive and at most 1,000.");
    }

    private static void CheckSide(ThreadSide side)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
    }

    internal readonly record struct AmericanPipeExactDimensions(ThreadFraction Outside, ThreadFraction ThreadsPerInch, ThreadFraction HandTight,
        ThreadFraction E0, ThreadFraction E1, ThreadFraction E2, ThreadFraction L2, ThreadFraction Height)
    {
        internal AmericanPipeThreadBasicDimensions ToPublic() => new(Outside.ToCheckedDouble(), ThreadsPerInch.ToCheckedDouble(), HandTight.ToCheckedDouble(),
            Round(E0, 5), Round(E1, 5), Round(E2, 5), Round(L2, 4), Height.ToCheckedDouble(), E0.ToDouble(), E1.ToDouble(), E2.ToDouble(), L2.ToDouble());
    }
}
