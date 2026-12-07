// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ISO 2903 class limits in solidcore/src/threads/trapezoidal.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An ISO 2903-2 tolerance class for a metric trapezoidal thread.</summary>
public enum TrapezoidalThreadClass
{
    /// <summary>Nut class 7H.</summary>
    H7,
    /// <summary>Nut class 8H.</summary>
    H8,
    /// <summary>Nut class 9H.</summary>
    H9,
    /// <summary>Bolt class 7e.</summary>
    E7,
    /// <summary>Bolt class 8e.</summary>
    E8,
    /// <summary>Bolt class 8c.</summary>
    C8,
    /// <summary>Bolt class 9c.</summary>
    C9,
}

/// <summary>Gets class names, sides and the recommended ISO 2903-2 diameter ranges.</summary>
public static class TrapezoidalThreadClasses
{
    private static readonly (string Name, int Grade, TrapezoidalTolerancePosition Position, ushort MaximumDiameter)[] Classes =
    [
        ("7H", 7, TrapezoidalTolerancePosition.H, 300),
        ("8H", 8, TrapezoidalTolerancePosition.H, 300),
        ("9H", 9, TrapezoidalTolerancePosition.H, 100),
        ("7e", 7, TrapezoidalTolerancePosition.E, 300),
        ("8e", 8, TrapezoidalTolerancePosition.E, 300),
        ("8c", 8, TrapezoidalTolerancePosition.C, 300),
        ("9c", 9, TrapezoidalTolerancePosition.C, 100),
    ];

    /// <summary>Gets the class label with the standard's capitalization.</summary>
    public static string GetName(TrapezoidalThreadClass toleranceClass) => Classes[GetClassIndex(toleranceClass)].Name;

    /// <summary>Parses the standard's case-sensitive class label, ignoring surrounding spaces.</summary>
    public static bool TryParse(string? name, out TrapezoidalThreadClass toleranceClass)
    {
        var trimmed = name?.Trim();
        var index = Array.FindIndex(Classes, candidate => candidate.Name == trimmed);
        toleranceClass = index >= 0 ? (TrapezoidalThreadClass)index : default;
        return index >= 0;
    }

    /// <summary>Gets the pitch diameter tolerance grade.</summary>
    public static int GetGrade(TrapezoidalThreadClass toleranceClass) => Classes[GetClassIndex(toleranceClass)].Grade;

    /// <summary>Gets the tolerance position.</summary>
    public static TrapezoidalTolerancePosition GetPosition(TrapezoidalThreadClass toleranceClass) => Classes[GetClassIndex(toleranceClass)].Position;

    /// <summary>Gets the side that uses the tolerance class.</summary>
    public static ThreadSide GetSide(TrapezoidalThreadClass toleranceClass) =>
        GetPosition(toleranceClass) == TrapezoidalTolerancePosition.H ? ThreadSide.Internal : ThreadSide.External;

    /// <summary>Gets the recommended inclusive nominal diameter range in millimetres.</summary>
    public static (ushort Minimum, ushort Maximum) GetDiameterRange(TrapezoidalThreadClass toleranceClass) =>
        (8, Classes[GetClassIndex(toleranceClass)].MaximumDiameter);

    private static int GetClassIndex(TrapezoidalThreadClass toleranceClass) => (uint)toleranceClass < (uint)Classes.Length
        ? (int)toleranceClass
        : throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The trapezoidal tolerance class is unrecognized.");
}

/// <summary>The limits of a trapezoidal fit and their tolerance basis.</summary>
/// <param name="ToleranceClass">The requested tolerance class.</param>
/// <param name="Side">The side associated with the class.</param>
/// <param name="Diameters">The limits in millimetres. The nut's upper major diameter is absent.</param>
/// <param name="DeviationMicrometres">The signed fundamental deviation.</param>
/// <param name="PitchToleranceMicrometres">The pitch diameter tolerance.</param>
/// <param name="CrestToleranceMicrometres">The grade-four tolerance of the nut's minor or the bolt's major diameter.</param>
/// <param name="RootToleranceMicrometres">The tolerance of the bolt's minor diameter, if applicable.</param>
/// <param name="PitchToleranceSource">The source that supplies the pitch diameter tolerance.</param>
/// <param name="HasStandardEvidence">Whether ISO pages supply all tolerances used in the limits.</param>
/// <param name="Corrections">The table cells retained in place of the calculated values.</param>
public sealed record TrapezoidalThreadClassLimits(TrapezoidalThreadClass ToleranceClass, ThreadSide Side, ThreadSizeLimits Diameters,
    int DeviationMicrometres, int PitchToleranceMicrometres, int CrestToleranceMicrometres, int? RootToleranceMicrometres,
    TrapezoidalToleranceSource PitchToleranceSource, bool HasStandardEvidence, ImmutableArray<TrapezoidalToleranceCorrection> Corrections);

public static partial class TrapezoidalThreadGeometry
{
    /// <summary>Computes class diameter limits at a whole-micrometre diameter and an ISO 2902 pitch.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The class, diameter or pitch is outside the supported input domain.</exception>
    /// <exception cref="KeyNotFoundException">A required pitch or tolerance source is unavailable.</exception>
    /// <exception cref="ArgumentException">The class diameter range or the resulting diameter limits are invalid.</exception>
    public static TrapezoidalThreadClassLimits GetClassLimits(double majorDiameter, double pitchMillimetres, TrapezoidalThreadClass toleranceClass)
    {
        if (majorDiameter is not (> 0 and <= 355))
            throw new ArgumentOutOfRangeException(nameof(majorDiameter), majorDiameter, "The nominal diameter must be above zero and at most 355 mm.");
        if (pitchMillimetres is not (> 0 and <= 1000))
            throw new ArgumentOutOfRangeException(nameof(pitchMillimetres), pitchMillimetres, "The pitch must be above zero and at most 1,000 mm.");
        if (!TrapezoidalPitch.TryFromMillimetres(pitchMillimetres, out var pitch))
            throw new KeyNotFoundException("The pitch is unavailable in the ISO 2902 pitch list.");

        var micrometres = (int)Math.Round(majorDiameter * 1000, MidpointRounding.AwayFromZero);
        if (micrometres / 1000.0 != majorDiameter)
            throw new ArgumentException("The major diameter must be a whole number of micrometres.", nameof(majorDiameter));
        var (minimum, maximum) = TrapezoidalThreadClasses.GetDiameterRange(toleranceClass);
        if (majorDiameter < minimum || majorDiameter > maximum)
            throw new ArgumentException("The diameter is outside the range ISO 2903-2 gives for the class.", nameof(majorDiameter));

        var period = (int)pitch.Micrometres;
        var clearance = 2 * (int)GetClearanceMicrometres(pitch.Millimetres);
        var side = TrapezoidalThreadClasses.GetSide(toleranceClass);
        var grade = TrapezoidalThreadClasses.GetGrade(toleranceClass);
        var pitchTable = IsoTrapezoidalThreadTolerance.GetPitchDiameterTolerance(majorDiameter, pitch, side, grade);
        var corrections = ImmutableArray.CreateBuilder<TrapezoidalToleranceCorrection>();
        AddCorrection(pitchTable.Value);
        var pitchDiameter = micrometres - period / 2;
        var pitchWidth = pitchTable.Value.Micrometres;
        var standardSource = IsStandard(pitchTable.Source);

        ThreadSizeLimits limits;
        int deviation = 0;
        int crestTolerance;
        int? rootTolerance = null;
        if (side == ThreadSide.Internal)
        {
            var crest = IsoTrapezoidalThreadTolerance.GetNutMinorTolerance(pitch);
            AddCorrection(crest);
            crestTolerance = crest.Micrometres;
            var minor = micrometres - period;
            limits = new(new(Mm(micrometres + clearance)), new(Mm(pitchDiameter), Mm(pitchDiameter + pitchWidth)),
                new(Mm(minor), Mm(minor + crestTolerance)));
        }
        else
        {
            var position = TrapezoidalThreadClasses.GetPosition(toleranceClass);
            var shift = IsoTrapezoidalThreadTolerance.GetDeviation(position, pitch);
            var crest = IsoTrapezoidalThreadTolerance.GetBoltMajorTolerance(pitch);
            var root = IsoTrapezoidalThreadTolerance.GetBoltMinorTolerance(majorDiameter, pitch, position, grade);
            AddCorrection(shift);
            AddCorrection(crest);
            deviation = -shift.Micrometres;
            crestTolerance = crest.Micrometres;
            rootTolerance = root.Value.Micrometres;
            var top = pitchDiameter + deviation;
            var rootMax = micrometres - period - clearance;
            limits = new(new(Mm(micrometres - crestTolerance), Mm(micrometres)), new(Mm(top - pitchWidth), Mm(top)),
                new(Mm(rootMax - rootTolerance.Value), Mm(rootMax)));
            standardSource &= IsStandard(root.Source);
        }
        var issue = limits.GetIssue();
        if (issue != ThreadSizeLimitIssue.None)
            throw new ArgumentException($"The trapezoidal limits cannot describe a valid thread ({issue}).", nameof(pitchMillimetres));

        return new(toleranceClass, side, limits, deviation, pitchWidth, crestTolerance, rootTolerance, pitchTable.Source,
            standardSource, corrections.ToImmutable());

        void AddCorrection(TrapezoidalToleranceValue value)
        {
            if (value.Correction is { } cell)
                corrections.Add(cell);
        }
    }

    private static double Mm(int micrometres) => micrometres / 1000.0;

    private static bool IsStandard(TrapezoidalToleranceSource source) =>
        source is TrapezoidalToleranceSource.Iso2903Table5 or TrapezoidalToleranceSource.Iso2903Part2Draft;
}
