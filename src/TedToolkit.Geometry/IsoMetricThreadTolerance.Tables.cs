// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tabulated tolerances and provenance in solidcore/src/threads/metric/iso965.rs.

namespace TedToolkit.Geometry;

/// <summary>The evidence supporting a tabulated pitch diameter tolerance.</summary>
public enum IsoMetricThreadToleranceStanding
{
    /// <summary>A primary standards source supports the value.</summary>
    Standard,
    /// <summary>Two publisher references give the same value.</summary>
    TwoPublishers,
    /// <summary>A single reference page supports the value.</summary>
    ReferencePage,
}

/// <summary>A reference value corrected using the progression between tolerance grades, in micrometres.</summary>
/// <param name="ReferenceMicrometres">The value as printed on the reference page.</param>
/// <param name="RestoredMicrometres">The corrected value.</param>
public readonly record struct IsoMetricThreadToleranceCorrection(double ReferenceMicrometres, double RestoredMicrometres);

/// <summary>A pitch diameter tolerance cell and the evidence supporting its value.</summary>
/// <param name="ToleranceMicrometres">The tolerance in micrometres.</param>
/// <param name="Standing">The evidence supporting the cell.</param>
/// <param name="Correction">The correction if the reference value was restored using its neighbours.</param>
public readonly record struct IsoMetricPitchToleranceCell(double ToleranceMicrometres, IsoMetricThreadToleranceStanding Standing,
    IsoMetricThreadToleranceCorrection? Correction);

public static partial class IsoMetricThreadTolerance
{
    private static ReadOnlySpan<int> TabulatedPitches =>
        [20, 25, 30, 35, 40, 45, 50, 60, 70, 75, 80, 100, 125, 150, 175, 200, 250, 300, 350, 400, 450, 500, 550, 600, 800];

    // These rows follow the diameter bands in DiameterBounds. Pitches are given in hundredths of a millimetre.
    private static readonly int[][] PitchRows =
    [
        [20, 25, 30],
        [20, 25, 35, 40, 45],
        [35, 50, 60, 70, 75, 80],
        [75, 100, 125, 150],
        [100, 125, 150, 175, 200, 250],
        [100, 150, 200, 300, 350, 400, 450],
        [150, 200, 300, 400, 500, 550, 600],
        [200, 300, 400, 600, 800],
        [300, 400, 600, 800],
    ];

    private static readonly (int Band, int Pitch, string Internal, string External)[] PrimaryEvidence =
    [
        (0, 20, "4", "3456"), (0, 25, "45", "3456"), (0, 30, "456", "3456"),
        (1, 20, "4", "3456"), (1, 25, "45", "3456"), (1, 35, "456", "67"),
        (1, 40, "456", "34567"), (1, 45, "456", "34567"),
        (2, 35, "456", "34567"), (2, 50, "467", "6"), (2, 60, "4567", "34567"),
        (2, 70, "4567", "34567"), (2, 75, "4567", "34567"), (2, 80, "468", "689"),
        (3, 100, "46", "46"), (3, 125, "6", "6"), (3, 150, "6", "6"),
        (4, 125, "6", "6"), (4, 150, "6", "6"), (4, 175, "6", "6"), (4, 200, "6", "6"), (4, 250, "6", "6"),
        (5, 150, "6", "4"), (5, 200, "6", "6"), (5, 300, "6", "6"), (5, 350, "6", "6"), (5, 400, "6", "6"), (5, 450, "6", "6"),
        (6, 300, "6", "6"), (6, 400, "6", "6"), (6, 500, "6", "6"), (6, 550, "6", "6"), (6, 600, "6", "6"),
    ];

    private static readonly (int Band, int Pitch, string Internal, string External)[] ReferencePageEvidence =
    [
        (3, 125, "", "89"), (4, 100, "", "9"),
        (7, 800, "45678", "3456789"), (8, 400, "8", ""), (8, 800, "45678", "3456789"),
    ];

    /// <summary>Computes the fundamental deviation in micrometres from the ISO 965-1 formula.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The pitch or position is outside the formula domain.</exception>
    /// <exception cref="ArgumentException">The position requires a tabulated pitch at this size.</exception>
    /// <exception cref="InvalidOperationException">The formula has no deviation at this pitch and position.</exception>
    public static double GetFundamentalDeviation(double pitchMillimetres, IsoMetricThreadPosition position)
    {
        CheckPitch(pitchMillimetres);
        GetSide(position);
        if (!IsTabulatedPitch(pitchMillimetres) && (position == IsoMetricThreadPosition.ExternalF
            || (position == IsoMetricThreadPosition.ExternalE && pitchMillimetres < 1)))
            throw new ArgumentException("This tolerance position requires a tabulated pitch at the specified size.", nameof(position));

        return DeviationByFormula(pitchMillimetres, position)
            ?? throw new InvalidOperationException("No fundamental deviation is available at the specified pitch and position.");
    }

    /// <summary>Gets the table 1 deviation in micrometres, with the published overrides.</summary>
    /// <returns>The deviation, or <see langword="null"/> when the table has no applicable cell.</returns>
    public static double? GetTabulatedFundamentalDeviation(double pitchMillimetres, IsoMetricThreadPosition position)
    {
        var pitch = ThreadNumberRounding.MatchPositiveHundredths(pitchMillimetres);
        if (!TabulatedPitches.Contains(pitch))
            return null;
        return (pitch, position) switch
        {
            (45, IsoMetricThreadPosition.ExternalF) => -35,
            (50, IsoMetricThreadPosition.ExternalE) => -50,
            (60, IsoMetricThreadPosition.ExternalE) => -53,
            (60, IsoMetricThreadPosition.ExternalF) => -36,
            (75, IsoMetricThreadPosition.InternalG) => 22,
            (75, IsoMetricThreadPosition.ExternalE) => -56,
            (75, IsoMetricThreadPosition.ExternalG) => -22,
            (80, IsoMetricThreadPosition.ExternalF) => -38,
            (125, IsoMetricThreadPosition.ExternalF) => -42,
            (150, IsoMetricThreadPosition.ExternalF) => -45,
            (175, IsoMetricThreadPosition.ExternalF) => -48,
            (200, IsoMetricThreadPosition.ExternalF) => -52,
            (250, IsoMetricThreadPosition.ExternalF) => -58,
            (350, IsoMetricThreadPosition.ExternalF) => -70,
            (800, IsoMetricThreadPosition.InternalG) => 100,
            (800, IsoMetricThreadPosition.ExternalG) => -100,
            _ => DeviationByFormula(pitch / 100.0, position),
        };
    }

    /// <summary>Gets the tabulated crest diameter tolerance in micrometres.</summary>
    /// <returns>The tolerance, or <see langword="null"/> when tables 2 and 3 have no applicable cell.</returns>
    public static double? GetTabulatedCrestTolerance(double pitchMillimetres, ThreadSide side, int grade)
    {
        var pitch = ThreadNumberRounding.MatchPositiveHundredths(pitchMillimetres);
        var canonical = pitch / 100.0;
        if (!TabulatedPitches.Contains(pitch) || !GradeApplies(side, isCrest: true, grade, canonical))
            return null;

        var offset = (side, pitch, grade) switch
        {
            (ThreadSide.Internal, 25, _) or (ThreadSide.External, 75, _) => -1,
            (ThreadSide.Internal, 50 or 250, _) or (ThreadSide.External, 400, _) or (ThreadSide.External, 800, 8) => 1,
            _ => 0,
        };
        return ReadCrestTolerance(canonical, side, grade, offset);
    }

    /// <summary>Gets the tabulated pitch diameter tolerance and its supporting evidence.</summary>
    /// <returns>The cell, or <see langword="null"/> when tables 4 and 5 have no applicable cell.</returns>
    public static IsoMetricPitchToleranceCell? GetTabulatedPitchTolerance(double diameterMillimetres, double pitchMillimetres,
        ThreadSide side, int grade) =>
        TryGetPitchRow(diameterMillimetres, pitchMillimetres, out var band, out var pitch) ? ReadPitchCell(band, pitch, side, grade) : null;

    internal static bool IsTabulatedPitch(double pitch) => TabulatedPitches.Contains(ThreadNumberRounding.MatchPositiveHundredths(pitch));

    internal static bool TryGetPitchRow(double diameter, double pitch, out int band, out int rowPitch)
    {
        band = GetBandIndex(diameter);
        rowPitch = ThreadNumberRounding.MatchPositiveHundredths(pitch);
        return band >= 0 && PitchRows[band].AsSpan().Contains(rowPitch);
    }

    internal static IsoMetricPitchToleranceCell? ReadPitchCell(int band, int pitch, ThreadSide side, int grade)
    {
        var canonical = pitch / 100.0;
        if (!GradeApplies(side, isCrest: false, grade, canonical) || (band, pitch, side, grade) == (5, 100, ThreadSide.Internal, 8))
            return null;

        var offset = (band, pitch) switch
        {
            (2, 50) or (6, 500) => -1,
            (8, 300) => 1,
            _ => 0,
        };
        var standing = HasEvidence(PrimaryEvidence, band, pitch, side, grade) ? IsoMetricThreadToleranceStanding.Standard
            : HasEvidence(ReferencePageEvidence, band, pitch, side, grade) ? IsoMetricThreadToleranceStanding.ReferencePage
            : IsoMetricThreadToleranceStanding.TwoPublishers;
        IsoMetricThreadToleranceCorrection? correction = (band, pitch, side, grade) switch
        {
            (7, 800, ThreadSide.External, 3) => new(175, 170),
            (8, 400, ThreadSide.Internal, 8) => new(60, 600),
            _ => null,
        };
        return new(ReadPitchTolerance(band, canonical, side, grade, offset), standing, correction);
    }

    internal static ThreadSide GetSide(IsoMetricThreadPosition position) => position switch
    {
        IsoMetricThreadPosition.InternalG or IsoMetricThreadPosition.InternalH => ThreadSide.Internal,
        IsoMetricThreadPosition.ExternalE or IsoMetricThreadPosition.ExternalF or IsoMetricThreadPosition.ExternalG
            or IsoMetricThreadPosition.ExternalH => ThreadSide.External,
        _ => throw new ArgumentOutOfRangeException(nameof(position), position, "The tolerance position is unrecognized."),
    };

    private static double? DeviationByFormula(double pitch, IsoMetricThreadPosition position)
    {
        if (position is IsoMetricThreadPosition.InternalH or IsoMetricThreadPosition.ExternalH)
            return 0;
        var (constant, minimum) = position switch
        {
            IsoMetricThreadPosition.InternalG or IsoMetricThreadPosition.ExternalG => (15.0, 0.0),
            IsoMetricThreadPosition.ExternalF => (30.0, .35),
            IsoMetricThreadPosition.ExternalE => (50.0, .50),
            _ => (0.0, double.PositiveInfinity),
        };
        if (pitch < minimum - PitchBoundaryTolerance)
            return null;
        var deviation = ReadTolerance(constant + 11 * pitch, 0);
        return position == IsoMetricThreadPosition.InternalG ? deviation : -deviation;
    }

    private static bool HasEvidence((int Band, int Pitch, string Internal, string External)[] rows, int band, int pitch, ThreadSide side, int grade)
    {
        var digit = (char)('0' + grade);
        foreach (var row in rows)
        {
            if (row.Band == band && row.Pitch == pitch && (side == ThreadSide.Internal ? row.Internal : row.External).Contains(digit))
                return true;
        }
        return false;
    }

}
