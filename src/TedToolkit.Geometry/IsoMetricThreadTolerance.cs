// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the formula-based crest and pitch diameter tolerances in solidcore/src/threads/metric/iso965.rs.

namespace TedToolkit.Geometry;

/// <summary>Computes ISO 965-1 fundamental deviations and diameter tolerances from the formulas and table values.</summary>
public static partial class IsoMetricThreadTolerance
{
    private const double PitchBoundaryTolerance = 1e-9;

    private static ReadOnlySpan<double> DiameterBounds => [.99, 1.4, 2.8, 5.6, 11.2, 22.4, 45, 90, 180, 355];

    /// <summary>Gets the calculated crest diameter tolerance in micrometres for the requested side and grade.</summary>
    /// <param name="pitchMillimetres">The pitch in millimetres.</param>
    /// <param name="side">Selects the external major diameter or internal minor diameter.</param>
    /// <param name="grade">The requested ISO tolerance grade.</param>
    /// <exception cref="ArgumentOutOfRangeException">The pitch, side or grade is outside the supported formula domain.</exception>
    public static double GetCrestTolerance(double pitchMillimetres, ThreadSide side, int grade)
    {
        CheckPitch(pitchMillimetres);
        CheckGrade(side, grade, pitchMillimetres, isCrest: true);
        return ReadCrestTolerance(pitchMillimetres, side, grade, 0);
    }

    /// <summary>Gets the calculated pitch diameter tolerance in micrometres for the applicable diameter band.</summary>
    /// <param name="diameterMillimetres">The nominal diameter in millimetres.</param>
    /// <param name="pitchMillimetres">The pitch in millimetres.</param>
    /// <param name="side">The external or internal side of the thread.</param>
    /// <param name="grade">The requested ISO tolerance grade.</param>
    /// <exception cref="ArgumentOutOfRangeException">The diameter, pitch, side or grade is outside the supported formula domain.</exception>
    public static double GetPitchTolerance(double diameterMillimetres, double pitchMillimetres, ThreadSide side, int grade)
    {
        var band = GetBandIndex(diameterMillimetres);
        if (band < 0)
            throw new ArgumentOutOfRangeException(nameof(diameterMillimetres), diameterMillimetres, "Diameter must be above 0.99 mm and at most 355 mm.");
        CheckPitch(pitchMillimetres);
        CheckGrade(side, grade, pitchMillimetres, isCrest: false);
        return ReadPitchTolerance(band, pitchMillimetres, side, grade, 0);
    }

    private static double ReadCrestTolerance(double pitch, ThreadSide side, int grade, int offset)
    {
        var gradeSix = side == ThreadSide.External ? 180 * Math.Pow(pitch, 2.0 / 3) - 3.15 / Math.Sqrt(pitch)
            : pitch < 1 ? 433 * pitch - 190 * Math.Pow(pitch, 1.22) : 230 * Math.Pow(pitch, .7);
        return ReadTolerance(gradeSix, 4 * (grade - 6) + offset);
    }

    private static double ReadPitchTolerance(int band, double pitch, ThreadSide side, int grade, int offset)
    {
        var bounds = DiameterBounds;
        var mean = Math.Sqrt(bounds[band] * bounds[band + 1]);
        var gradeSix = 90 * Math.Pow(pitch, .4) * Math.Pow(mean, .1);
        return ReadTolerance(gradeSix, 4 * (grade - 6) + (side == ThreadSide.Internal ? 5 : 0) + offset);
    }

    private static int GetBandIndex(double diameter)
    {
        var bounds = DiameterBounds;
        if (!(diameter > bounds[0] && diameter <= bounds[^1]))
            return -1;
        var band = 1;
        while (diameter > bounds[band])
            band++;
        return band - 1;
    }

    private static double ReadTolerance(double gradeSixMicrometres, int stepOffset)
    {
        if (ThreadToleranceR40.GetNearestStep(gradeSixMicrometres, tiesGoUp: true) is { } step
            && ThreadToleranceR40.GetPrintedNumber(step + stepOffset) is { } tolerance)
            return tolerance;
        throw new ArithmeticException("The thread diameter tolerance does not have a finite preferred number.");
    }

    private static void CheckPitch(double pitchMillimetres)
    {
        if (!(pitchMillimetres >= .2 - PitchBoundaryTolerance && pitchMillimetres <= 8))
            throw new ArgumentOutOfRangeException(nameof(pitchMillimetres), pitchMillimetres, "Pitch must lie in the 0.2 mm to 8 mm formula span.");
    }

    private static void CheckGrade(ThreadSide side, int grade, double pitch, bool isCrest)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");

        var minimum = MinimumGradePitch(side, isCrest, grade)
            ?? throw new ArgumentOutOfRangeException(nameof(grade), grade, "This side and diameter do not have the requested tolerance grade.");
        if (pitch < minimum - PitchBoundaryTolerance)
            throw new ArgumentOutOfRangeException(nameof(grade), grade, "The selected grade requires a larger pitch.");
    }

    internal static bool HasGrade(ThreadSide side, bool isCrest, int grade) => MinimumGradePitch(side, isCrest, grade).HasValue;

    private static bool GradeApplies(ThreadSide side, bool isCrest, int grade, double pitch) =>
        MinimumGradePitch(side, isCrest, grade) is { } minimum && pitch >= minimum - PitchBoundaryTolerance;

    private static double? MinimumGradePitch(ThreadSide side, bool isCrest, int grade) =>
        (side, isCrest, grade) switch
        {
            (ThreadSide.Internal, _, 4) => 0,
            (ThreadSide.Internal, _, 5) => .25,
            (ThreadSide.Internal, _, 6) => .3,
            (ThreadSide.Internal, _, 7) => .5,
            (ThreadSide.Internal, _, 8) => .8,
            (ThreadSide.External, true, 4 or 6) => 0,
            (ThreadSide.External, true, 8) => .8,
            (ThreadSide.External, false, >= 3 and <= 6) => 0,
            (ThreadSide.External, false, 7) => .35,
            (ThreadSide.External, false, 8 or 9) => .8,
            _ => null,
        };
}
