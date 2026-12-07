// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Acme fit constructions and printed corrections in solidcore/src/threads/acme.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A diameter limit of a fitted Acme thread.</summary>
public enum AcmeThreadQuantity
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

/// <summary>A handbook value that differs from the calculated Acme limit in inches.</summary>
/// <param name="Quantity">The affected diameter limit.</param>
/// <param name="PrintedValue">The value printed by the handbook.</param>
/// <param name="Construction">The value given by the construction.</param>
public readonly record struct AcmeThreadLimitNote(AcmeThreadQuantity Quantity, double PrintedValue, double Construction);

/// <summary>The Acme fit limits of one side in inches.</summary>
/// <param name="ToleranceClass">The fit class.</param>
/// <param name="Side">The external or internal thread.</param>
/// <param name="Diameters">The major, pitch and minor diameter limits.</param>
/// <param name="Allowance">The allowance on the external pitch diameter when the class uses one.</param>
/// <param name="PitchTolerance">The rounded pitch diameter tolerance.</param>
/// <param name="BasicMajorDiameter">The nominal or reduced major diameter used to compute the fit.</param>
/// <param name="RetainedValues">Handbook values used in place of the calculated ones.</param>
/// <param name="Misprints">Misprinted handbook values excluded from the fit.</param>
public sealed record AcmeThreadClassLimits(AcmeThreadClass ToleranceClass, ThreadSide Side, ThreadSizeLimits Diameters,
    double? Allowance, double PitchTolerance, double BasicMajorDiameter, ImmutableArray<AcmeThreadLimitNote> RetainedValues,
    ImmutableArray<AcmeThreadLimitNote> Misprints);

public static partial class AcmeThreadGeometry
{
    private static readonly double[] AllowanceRangeEnds =
    [
        0, 3.0 / 16, 5.0 / 16, 7.0 / 16, 9.0 / 16, 11.0 / 16, 13.0 / 16, 15.0 / 16, 17.0 / 16,
        19.0 / 16, 21.0 / 16, 23.0 / 16, 25.0 / 16, 15.0 / 8, 17.0 / 8, 19.0 / 8, 21.0 / 8, 23.0 / 8,
        13.0 / 4, 15.0 / 4, 17.0 / 4, 19.0 / 4, 11.0 / 2,
    ];

    private static readonly (uint Sixteenths, ushort Tpi, AcmeThreadClass Class, double Value)[] RetainedMinorMinimums =
    [
        (56, 2, AcmeThreadClass.C2, 2.9314), (28, 4, AcmeThreadClass.C3, 1.4640),
        (56, 2, AcmeThreadClass.C3, 2.9574), (72, 2, AcmeThreadClass.C3, 3.9563),
        (72, 2, AcmeThreadClass.C4, 3.9631), (56, 2, AcmeThreadClass.C5, 2.9106),
        (72, 2, AcmeThreadClass.C5, 3.9033), (72, 2, AcmeThreadClass.C6, 3.9101),
    ];

    /// <summary>Gets the handbook's Acme crest clearance for the number of threads per inch.</summary>
    /// <returns>The clearance in inches on the external minor and internal major diameters.</returns>
    public static double GetCrestClearance(double threadsPerInch) => threadsPerInch <= 10 ? .020 : .010;

    /// <summary>Computes the inch limits of one side of an Acme thread in the supplied class.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A dimension, fit class, series or side is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The size does not accept the class, or the rounded limits cannot describe a valid thread.</exception>
    public static AcmeThreadClassLimits GetClassLimits(AcmeThreadSeries series, double majorDiameter, double threadsPerInch,
        AcmeThreadClass toleranceClass, ThreadSide side)
    {
        if ((uint)toleranceClass > (uint)AcmeThreadClass.Sanitary)
            throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The Acme tolerance class is unrecognized.");
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
        if ((uint)series > (uint)AcmeThreadSeries.SanitaryFitting)
            throw new ArgumentOutOfRangeException(nameof(series), series, "The Acme series is unrecognized.");
        if (!AcmeThreadClasses.IsInSeries(toleranceClass, series))
            throw new ArgumentException("The tolerance class does not belong to the Acme series.", nameof(toleranceClass));

        var maxDiameter = series == AcmeThreadSeries.SanitaryFitting ? 100.0 : 5.5;
        if (!(majorDiameter > 0 && majorDiameter <= maxDiameter))
            throw new ArgumentOutOfRangeException(nameof(majorDiameter), majorDiameter, "The major diameter is outside the range for this Acme series.");
        if (!UnifiedThreadGeometry.IsSupportedDimension(threadsPerInch))
            throw new ArgumentOutOfRangeException(nameof(threadsPerInch), threadsPerInch, "The thread count must be above zero and at most 1,000 per inch.");

        var centralizing = AcmeThreadClasses.IsCentralizing(toleranceClass);
        if (centralizing && majorDiameter < .5)
            throw new ArgumentException("The centralizing classes begin at 1/2 inch.", nameof(majorDiameter));

        var factors = GetFactors(toleranceClass);
        var pitch = 1 / threadsPerInch;
        if (!double.IsFinite(pitch))
            throw new ArgumentException("The pitch is too coarse to produce finite diameter limits.", nameof(threadsPerInch));
        var exactTolerance = factors.Pitch * Math.Sqrt(pitch) + factors.Diameter * Math.Sqrt(majorDiameter);
        AcmeThreadClassLimits result;
        if (series == AcmeThreadSeries.SanitaryFitting)
        {
            result = BuildSanitary(majorDiameter, pitch, exactTolerance, side);
        }
        else
        {
            var allowance = GetAllowance(majorDiameter, factors.Allowance);
            var clearance = GetCrestClearance(threadsPerInch);
            result = centralizing
                ? BuildCentralizing(majorDiameter, threadsPerInch, pitch, toleranceClass, side, factors, exactTolerance, allowance, clearance)
                : BuildGeneral(majorDiameter, pitch, toleranceClass, side, exactTolerance, allowance, clearance, series == AcmeThreadSeries.Stub);
        }

        var issue = result.Diameters.GetIssue();
        if (issue != ThreadSizeLimitIssue.None)
            throw new ArgumentException($"The rounded Acme limits cannot describe a valid thread ({issue}).", nameof(threadsPerInch));
        return result;
    }

    private static AcmeThreadClassLimits BuildGeneral(double d, double pitch, AcmeThreadClass toleranceClass, ThreadSide side,
        double exact, double allowance, double clearance, bool stub)
    {
        var height = (stub ? .3 : .5) * pitch;
        var tolerance = RoundEven(exact);
        var crest = Math.Max(.05 * pitch, .005);
        var pitchDiameter = RoundEven(d - height);
        var minor = RoundEven(d - 2 * height);
        var external = side == ThreadSide.External;
        var limits = external
            ? new ThreadSizeLimits(new(RoundEven(d - crest), RoundEven(d)),
                new(RoundEven(pitchDiameter - allowance - tolerance), RoundEven(pitchDiameter - allowance)),
                new(RoundEven(minor - clearance - (stub ? tolerance : 1.5 * exact)), RoundEven(minor - clearance)))
            : new ThreadSizeLimits(new(RoundEven(d + clearance), RoundEven(d + clearance + (stub ? tolerance : clearance))),
                new(pitchDiameter, RoundEven(pitchDiameter + tolerance)), new(minor, RoundEven(minor + crest)));
        return new(toleranceClass, side, limits, external ? allowance : null, tolerance, RoundEven(d), [], []);
    }

    private static AcmeThreadClassLimits BuildCentralizing(double d, double tpi, double pitch, AcmeThreadClass toleranceClass, ThreadSide side,
        ClassFactors factors, double exact, double allowance, double clearance)
    {
        var rootD = Math.Sqrt(d);
        var reduced = AcmeThreadClasses.UsesReducedDiameter(toleranceClass);
        var baseDiameter = reduced ? RoundEven(d - .025 * rootD) : d;
        var tolerance = RoundEven(exact);
        var external = side == ThreadSide.External;
        ThreadSizeLimits limits;
        ImmutableArray<AcmeThreadLimitNote> retained = [];
        ImmutableArray<AcmeThreadLimitNote> misprints = [];
        if (external)
        {
            var upperPitch = RoundEven(baseDiameter - .5 * pitch - allowance);
            var upperMinor = RoundEven(baseDiameter - pitch - clearance);
            var lowerMinor = RoundEven(upperMinor - 1.5 * exact);
            foreach (var cell in RetainedMinorMinimums)
            {
                if (cell.Class == toleranceClass && SameSize(cell.Sixteenths, cell.Tpi, d, tpi))
                {
                    retained = [new(AcmeThreadQuantity.MinorMinimum, cell.Value, lowerMinor)];
                    lowerMinor = cell.Value;
                    break;
                }
            }
            limits = new(new(RoundEven(baseDiameter - RoundEven(factors.MajorExternal * rootD)), RoundEven(baseDiameter)),
                new(RoundEven(upperPitch - tolerance), upperPitch), new(lowerMinor, upperMinor));
        }
        else
        {
            var major = RoundEven(baseDiameter + RoundEven(.001 * rootD));
            var maximumMajor = RoundEven(major + RoundEven(factors.MajorInternal * rootD));
            var pitchDiameter = RoundEven(baseDiameter - .5 * pitch);
            var minor = RoundEven(baseDiameter - .9 * pitch);
            limits = new(new(major, maximumMajor), new(pitchDiameter, RoundEven(pitchDiameter + tolerance)),
                new(minor, RoundEven(minor + RoundEven(Math.Max(.05 * pitch, .005)))));
            if (reduced && SameSize(80, 2, d, tpi))
            {
                misprints =
                [
                    new(AcmeThreadQuantity.MajorMinimum, 4.4963, major),
                    new(AcmeThreadQuantity.MajorMaximum, toleranceClass == AcmeThreadClass.C5 ? 4.5041 : 4.5008, maximumMajor),
                ];
            }
        }
        return new(toleranceClass, side, limits, external ? allowance : null, tolerance, RoundEven(baseDiameter), retained, misprints);
    }

    private static AcmeThreadClassLimits BuildSanitary(double d, double pitch, double exact, ThreadSide side)
    {
        var tolerance = ThreadNumberRounding.RoundFourWithEpsilon(exact);
        var external = side == ThreadSide.External;
        var major = external ? d : d + .035;
        var pitchDiameter = external ? d - pitch / 2 : d - pitch / 2 + .015;
        var minor = external ? d - pitch - .020 : d - pitch + .015;
        ThreadDiameterLimits MakeBounds(double reference) => external
            ? new(ThreadNumberRounding.RoundFourWithEpsilon(reference - tolerance), ThreadNumberRounding.RoundFourWithEpsilon(reference))
            : new(ThreadNumberRounding.RoundFourWithEpsilon(reference), ThreadNumberRounding.RoundFourWithEpsilon(reference + tolerance));
        return new(AcmeThreadClass.Sanitary, side, new(MakeBounds(major), MakeBounds(pitchDiameter), MakeBounds(minor)),
            null, tolerance, ThreadNumberRounding.RoundFourWithEpsilon(d), [], []);
    }

    private static ClassFactors GetFactors(AcmeThreadClass toleranceClass) => toleranceClass switch
    {
        AcmeThreadClass.G3 => new(.014, .0028, .006, 0, 0),
        AcmeThreadClass.G4 => new(.010, .002, .004, 0, 0),
        AcmeThreadClass.C2 => new(.030, .006, .008, .0035, .0035),
        AcmeThreadClass.C3 => new(.014, .0028, .006, .0015, .0035),
        AcmeThreadClass.C4 => new(.010, .002, .004, .0010, .0020),
        AcmeThreadClass.C5 => new(.014, .0028, .008, .0015, .0035),
        AcmeThreadClass.C6 => new(.010, .002, .006, .0010, .0020),
        _ => new(.030, .006, .008, 0, 0),
    };

    private static double GetAllowance(double diameter, double factor)
    {
        var index = Array.FindIndex(AllowanceRangeEnds, bound => bound >= diameter);
        return RoundEven(factor * Math.Sqrt((AllowanceRangeEnds[index - 1] + AllowanceRangeEnds[index]) / 2));
    }

    private static bool SameSize(uint sixteenths, ushort threads, double diameter, double tpi) =>
        Math.Abs(sixteenths / 16.0 - diameter) < 1e-9 && Math.Abs(threads - tpi) < 1e-9;

    private static double RoundEven(double value) => (double)ThreadNumberRounding.RoundDecimalToEven(value, 10, 4);

    private readonly record struct ClassFactors(double Pitch, double Diameter, double Allowance, double MajorExternal, double MajorInternal);
}
