// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ISO 2903 tolerance rules and evidence table in solidcore/src/threads/trapezoidal.rs.

namespace TedToolkit.Geometry;

/// <summary>The ISO 2903 diameter bands in increasing order.</summary>
public enum TrapezoidalDiameterBand
{
    /// <summary>Over 5.6 mm through 11.2 mm.</summary>
    Over5Point6,
    /// <summary>Over 11.2 mm through 22.4 mm.</summary>
    Over11Point2,
    /// <summary>Over 22.4 mm through 45 mm.</summary>
    Over22Point4,
    /// <summary>Over 45 mm through 90 mm.</summary>
    Over45,
    /// <summary>Over 90 mm through 180 mm.</summary>
    Over90,
    /// <summary>Over 180 mm through 355 mm.</summary>
    Over180,
}

/// <summary>The position of a trapezoidal nut or bolt fit.</summary>
public enum TrapezoidalTolerancePosition
{
    /// <summary>Nut position H.</summary>
    H,
    /// <summary>Bolt position c.</summary>
    C,
    /// <summary>Bolt position e.</summary>
    E,
}

/// <summary>The source that supplies a tabulated ISO 2903 pitch diameter tolerance.</summary>
public enum TrapezoidalToleranceSource
{
    /// <summary>ISO 2903:1993 table 5.</summary>
    Iso2903Table5,
    /// <summary>The final draft of ISO 2903-2.</summary>
    Iso2903Part2Draft,
    /// <summary>A reference chart.</summary>
    ReferenceChart,
    /// <summary>An ISO 965-1 value used for a cell with an inconsistent reference chart value.</summary>
    Iso965InsteadOfChart,
}

/// <summary>The quantity in a trapezoidal tolerance table that has a retained correction.</summary>
public enum TrapezoidalToleranceQuantity
{
    /// <summary>The magnitude of the fundamental deviation of position c.</summary>
    DeviationC,
    /// <summary>The nut's minor diameter tolerance.</summary>
    NutMinorTolerance,
    /// <summary>The bolt's major diameter tolerance.</summary>
    BoltMajorTolerance,
    /// <summary>The bolt's pitch diameter tolerance.</summary>
    BoltPitchTolerance,
    /// <summary>The nut's pitch diameter tolerance.</summary>
    NutPitchTolerance,
}

/// <summary>A tabulated trapezoidal tolerance value that differs from its construction.</summary>
/// <param name="Quantity">The affected tolerance or magnitude of a deviation.</param>
/// <param name="PitchMicrometres">The pitch of the corrected row.</param>
/// <param name="DiameterBand">The diameter band when the quantity depends on it.</param>
/// <param name="Grade">The grade of a pitch diameter tolerance or null for a fixed-grade quantity.</param>
/// <param name="Micrometres">The value retained from the table.</param>
/// <param name="RuleMicrometres">The rule's value.</param>
/// <param name="IsFromStandard">Whether ISO 2903 supplies the retained value.</param>
public readonly record struct TrapezoidalToleranceCorrection(TrapezoidalToleranceQuantity Quantity, uint PitchMicrometres,
    TrapezoidalDiameterBand? DiameterBand, int? Grade, int Micrometres, int RuleMicrometres, bool IsFromStandard);

/// <summary>A trapezoidal tolerance or deviation magnitude and its formula-based value in micrometres.</summary>
/// <param name="Micrometres">The applied value.</param>
/// <param name="RuleMicrometres">The rule's value before retained corrections.</param>
/// <param name="Correction">The retained cell when applicable.</param>
public readonly record struct TrapezoidalToleranceValue(int Micrometres, int RuleMicrometres, TrapezoidalToleranceCorrection? Correction);

/// <summary>A tabulated tolerance and its supporting source.</summary>
/// <param name="Value">The tolerance in micrometres and any retained correction.</param>
/// <param name="Source">The source that supplies the table cell.</param>
public readonly record struct TrapezoidalTabulatedTolerance(TrapezoidalToleranceValue Value, TrapezoidalToleranceSource Source);

/// <summary>Evaluates ISO 2903 trapezoidal thread tolerances and their published source coverage.</summary>
public static class IsoTrapezoidalThreadTolerance
{
    private static readonly double[] BandEnds = [5.6, 11.2, 22.4, 45, 90, 180, 355];

    // Published pitch cells by diameter band. The first three bands draw bolt tolerances from table 5.
    private static readonly uint[][] TabledPitches =
    [
        [1500, 2000, 3000],
        [2000, 3000, 4000, 5000, 8000],
        [3000, 5000, 6000, 7000, 8000, 10000, 12000],
        [3000, 4000, 8000, 9000, 10000, 12000, 14000, 16000, 18000],
        [4000, 6000, 8000, 12000, 14000, 16000, 18000, 20000, 22000, 24000, 28000],
        [4000, 8000, 12000, 18000, 20000, 22000, 24000, 32000, 36000, 40000, 44000],
    ];

    private static readonly TrapezoidalToleranceCorrection[] Retained =
    [
        new(TrapezoidalToleranceQuantity.DeviationC, 1500, null, null, 140, 132, true),
        new(TrapezoidalToleranceQuantity.DeviationC, 2000, null, null, 150, 140, true),
        new(TrapezoidalToleranceQuantity.BoltMajorTolerance, 4000, null, null, 300, 280, true),
        new(TrapezoidalToleranceQuantity.NutMinorTolerance, 12000, null, null, 800, 850, true),
        new(TrapezoidalToleranceQuantity.BoltPitchTolerance, 4000, TrapezoidalDiameterBand.Over11Point2, 9, 400, 425, true),
        new(TrapezoidalToleranceQuantity.BoltPitchTolerance, 12000, TrapezoidalDiameterBand.Over22Point4, 9, 710, 670, true),
        new(TrapezoidalToleranceQuantity.BoltPitchTolerance, 18000, TrapezoidalDiameterBand.Over45, 7, 560, 530, false),
        new(TrapezoidalToleranceQuantity.NutPitchTolerance, 18000, TrapezoidalDiameterBand.Over45, 7, 750, 710, false),
    ];

    /// <summary>Gets the exclusive lower and inclusive upper diameter bounds of a band in millimetres.</summary>
    public static (double ExclusiveMinimum, double InclusiveMaximum) GetBandBounds(TrapezoidalDiameterBand band)
    {
        var index = (int)band;
        if ((uint)index >= (uint)(BandEnds.Length - 1))
            throw new ArgumentOutOfRangeException(nameof(band), band, "The ISO 2903 diameter band is unrecognized.");
        return (BandEnds[index], BandEnds[index + 1]);
    }

    /// <summary>Finds the ISO 2903 band containing a nominal diameter in millimetres.</summary>
    public static bool TryGetDiameterBand(double diameter, out TrapezoidalDiameterBand band)
    {
        band = default;
        if (diameter is not (> 5.6 and <= 355))
            return false;
        var index = Array.FindIndex(BandEnds, upper => diameter <= upper);
        band = (TrapezoidalDiameterBand)(index - 1);
        return true;
    }

    /// <summary>Gets the magnitude of the fundamental deviation in micrometres.</summary>
    public static TrapezoidalToleranceValue GetDeviation(TrapezoidalTolerancePosition position, TrapezoidalPitch pitch)
    {
        var p = RequirePitch(pitch);
        var e = p <= 6 ? 50 + 11 * p : 47.5 * Math.Sqrt(p);
        return position switch
        {
            TrapezoidalTolerancePosition.H => new(0, 0, null),
            TrapezoidalTolerancePosition.E => Unadjusted(R40(e)),
            TrapezoidalTolerancePosition.C => WithCorrection(R40(2 * e), TrapezoidalToleranceQuantity.DeviationC, pitch),
            _ => throw new ArgumentOutOfRangeException(nameof(position), position, "The ISO 2903 position is unrecognized."),
        };
    }

    /// <summary>Gets the grade-four tolerance on the nut's minor diameter.</summary>
    public static TrapezoidalToleranceValue GetNutMinorTolerance(TrapezoidalPitch pitch) =>
        WithCorrection(R40(.63 * 230 * Math.Pow(RequirePitch(pitch), .7)), TrapezoidalToleranceQuantity.NutMinorTolerance, pitch);

    /// <summary>Gets the grade-four tolerance on the bolt's major diameter.</summary>
    public static TrapezoidalToleranceValue GetBoltMajorTolerance(TrapezoidalPitch pitch)
    {
        var p = RequirePitch(pitch);
        return WithCorrection(R40(.63 * (180 * Math.Pow(p, 2.0 / 3) - 3.15 / Math.Sqrt(p))),
            TrapezoidalToleranceQuantity.BoltMajorTolerance, pitch);
    }

    /// <summary>Gets the pitch diameter tolerance where a published source covers the diameter, pitch, side and grade.</summary>
    /// <exception cref="KeyNotFoundException">A published cell is unavailable for the requested combination.</exception>
    public static TrapezoidalTabulatedTolerance GetPitchDiameterTolerance(double diameter, TrapezoidalPitch pitch, ThreadSide side, int grade)
    {
        CheckDiameter(diameter);
        RequirePitch(pitch);
        CheckSideAndGrade(side, grade);
        if (!TryGetDiameterBand(diameter, out var band) || !TabledPitches[(int)band].Contains(pitch.Micrometres))
            throw new KeyNotFoundException("An ISO 2903 pitch tolerance is unavailable for this diameter and pitch.");

        TrapezoidalToleranceSource source;
        var micrometres = pitch.Micrometres;
        if (side == ThreadSide.External)
        {
            source = band is <= TrapezoidalDiameterBand.Over22Point4
                ? TrapezoidalToleranceSource.Iso2903Table5 : TrapezoidalToleranceSource.ReferenceChart;
            if (grade != 7 && source != TrapezoidalToleranceSource.Iso2903Table5)
                throw new KeyNotFoundException("The reference chart gives only grade seven for this bolt pitch.");
        }
        else
        {
            if (grade != 7 || (band == TrapezoidalDiameterBand.Over180 && micrometres is 22000 or 40000 or 44000))
                throw new KeyNotFoundException("A published nut pitch tolerance is unavailable for this grade and pitch.");
            source = band switch
            {
                TrapezoidalDiameterBand.Over5Point6 when micrometres is 1500 or 2000 => TrapezoidalToleranceSource.Iso2903Part2Draft,
                TrapezoidalDiameterBand.Over180 when micrometres == 4000 => TrapezoidalToleranceSource.Iso965InsteadOfChart,
                _ => TrapezoidalToleranceSource.ReferenceChart,
            };
        }
        var rule = PredictPitchDiameterTolerance(band, pitch, side, grade);
        var quantity = side == ThreadSide.Internal ? TrapezoidalToleranceQuantity.NutPitchTolerance : TrapezoidalToleranceQuantity.BoltPitchTolerance;
        return new(WithCorrection(rule, quantity, pitch, band, grade), source);
    }

    /// <summary>Predicts the pitch diameter tolerance in micrometres using the ISO 2903 formula for grades seven through nine.</summary>
    public static int PredictPitchDiameterTolerance(TrapezoidalDiameterBand band, TrapezoidalPitch pitch, ThreadSide side, int grade)
    {
        CheckSideAndGrade(side, grade);
        var (lower, upper) = GetBandBounds(band);
        var value = 90 * Math.Pow(RequirePitch(pitch), .4) * Math.Pow(Math.Sqrt(lower * upper), .1);
        return NumberAt(R40Step(value) + 4 * (grade - 6) + (side == ThreadSide.Internal ? 5 : 0));
    }

    /// <summary>Gets the bolt minor diameter tolerance where the diameter, pitch, position and grade have a published source.</summary>
    /// <exception cref="KeyNotFoundException">A published bolt minor tolerance is unavailable for the requested combination.</exception>
    public static TrapezoidalTabulatedTolerance GetBoltMinorTolerance(double diameter, TrapezoidalPitch pitch,
        TrapezoidalTolerancePosition position, int grade)
    {
        CheckBoltPosition(position);
        var pitchTolerance = GetPitchDiameterTolerance(diameter, pitch, ThreadSide.External, grade);
        if (pitchTolerance.Source != TrapezoidalToleranceSource.Iso2903Table5 && position != TrapezoidalTolerancePosition.E)
            throw new KeyNotFoundException("The reference chart gives bolt minor tolerances for position e.");
        var deviation = GetDeviation(position, pitch);
        var pitchValue = pitchTolerance.Value;
        return new(new(FiveQuarters(pitchValue.Micrometres) + deviation.Micrometres,
            FiveQuarters(pitchValue.RuleMicrometres) + deviation.RuleMicrometres,
            pitchValue.Correction ?? deviation.Correction), pitchTolerance.Source);
    }

    /// <summary>Predicts the bolt minor diameter tolerance in micrometres using the ISO 2903 formula.</summary>
    public static int PredictBoltMinorTolerance(TrapezoidalDiameterBand band, TrapezoidalPitch pitch,
        TrapezoidalTolerancePosition position, int grade)
    {
        CheckBoltPosition(position);
        return FiveQuarters(PredictPitchDiameterTolerance(band, pitch, ThreadSide.External, grade)) + GetDeviation(position, pitch).Micrometres;
    }

    private static TrapezoidalToleranceValue WithCorrection(int rule, TrapezoidalToleranceQuantity quantity,
        TrapezoidalPitch pitch, TrapezoidalDiameterBand? band = null, int? grade = null)
    {
        foreach (var cell in Retained)
        {
            if (cell.Quantity == quantity && cell.PitchMicrometres == pitch.Micrometres && cell.DiameterBand == band && cell.Grade == grade)
                return new(cell.Micrometres, rule, cell);
        }
        return Unadjusted(rule);
    }

    private static TrapezoidalToleranceValue Unadjusted(int number) => new(number, number, null);

    private static int R40(double number) => NumberAt(R40Step(number));

    private static int R40Step(double number)
    {
        if (number <= 1)
            return 0;
        if (number >= 95_000)
            return 199;
        return ThreadToleranceR40.GetNearestStep(number, tiesGoUp: false) is int step
            ? Math.Min(step, 199)
            : throw new ArithmeticException("An ISO 2903 preferred-number step could not be determined.");
    }

    private static int NumberAt(int step)
    {
        var exact = ThreadToleranceR40.GetExactNumber(step);
        return step is >= 0 and < 200 && exact is double number && number == Math.Truncate(number)
            ? (int)number
            : throw new ArithmeticException("The ISO 2903 preferred number is outside the range of whole micrometres.");
    }

    private static int FiveQuarters(int width)
    {
        var (whole, remainder) = int.DivRem(width * 5, 4);
        return remainder == 3 || (remainder == 2 && width is not (170 or 250 or 630)) ? whole + 1 : whole;
    }

    private static void CheckDiameter(double diameter)
    {
        if (diameter is not (> 0 and <= 355))
            throw new ArgumentOutOfRangeException(nameof(diameter), diameter, "The ISO 2903 diameter must be above zero and at most 355 mm.");
    }

    private static double RequirePitch(TrapezoidalPitch pitch) => pitch.Micrometres > 0 ? pitch.Millimetres
        : throw new ArgumentOutOfRangeException(nameof(pitch), pitch, "The trapezoidal pitch is uninitialized.");

    private static void CheckSideAndGrade(ThreadSide side, int grade)
    {
        if (side is not (ThreadSide.Internal or ThreadSide.External))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
        if (grade is < 7 or > 9)
            throw new KeyNotFoundException("ISO 2903 pitch diameter tolerances use grades seven through nine.");
    }

    private static void CheckBoltPosition(TrapezoidalTolerancePosition position)
    {
        if (position == TrapezoidalTolerancePosition.H)
            throw new KeyNotFoundException("A bolt minor diameter tolerance is unavailable for the nut's H position.");
        if (position is not (TrapezoidalTolerancePosition.C or TrapezoidalTolerancePosition.E))
            throw new ArgumentOutOfRangeException(nameof(position), position, "The ISO 2903 bolt position is unrecognized.");
    }
}
