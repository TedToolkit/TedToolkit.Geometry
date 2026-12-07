// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts M and MJ class limits from solidcore/src/threads/metric.rs.

namespace TedToolkit.Geometry;

/// <summary>Whether the complete metric thread class calculation uses tabulated tolerances or needs a formula.</summary>
public enum MetricThreadToleranceSource
{
    /// <summary>All three tolerance ingredients are tabulated.</summary>
    Table,
    /// <summary>At least one ingredient uses the formula for an unlisted pitch or diameter band.</summary>
    Formula,
}

/// <summary>The diameter limits of a metric thread class and the tolerances used to compute them.</summary>
/// <param name="ToleranceClass">The position and grades applied to the thread.</param>
/// <param name="Diameters">The diameter limits in millimetres, rounded to three decimal places.</param>
/// <param name="DeviationMicrometres">The signed fundamental deviation in micrometres.</param>
/// <param name="PitchToleranceMicrometres">The pitch diameter tolerance in micrometres.</param>
/// <param name="CrestToleranceMicrometres">The crest diameter tolerance in micrometres.</param>
/// <param name="Source">Whether the ingredients are all tabulated.</param>
/// <param name="Standing">The supporting evidence for a fully tabulated calculation.</param>
/// <param name="Correction">The pitch diameter cell correction, if one was applied.</param>
public readonly record struct MetricThreadClassLimits(MetricThreadToleranceClass ToleranceClass, ThreadSizeLimits Diameters,
    double DeviationMicrometres, double PitchToleranceMicrometres, double CrestToleranceMicrometres, MetricThreadToleranceSource Source,
    IsoMetricThreadToleranceStanding? Standing, IsoMetricThreadToleranceCorrection? Correction);

public static partial class MetricThreadGeometry
{
    private const double MjMaximumMinorFactor = .505181;
    private const double MjMinimumMinorFactor = .565805;

    /// <summary>Calculates the major, pitch and minor diameter limits at a size in the ISO 965-1 tolerance domain.</summary>
    /// <remarks>An M external class has no minimum minor diameter. An internal class has no maximum major diameter.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The form, diameter or pitch is outside the supported range.</exception>
    /// <exception cref="ArgumentException">The class is invalid for the form or the resulting diameters do not describe a thread.</exception>
    /// <exception cref="InvalidOperationException">The selected class has no required value at a tabulated size.</exception>
    public static MetricThreadClassLimits GetClassLimits(MetricThreadForm form, double majorDiameter, double pitch,
        MetricThreadToleranceClass toleranceClass)
    {
        CheckForm(form);
        if (!(majorDiameter > .99 && majorDiameter <= 355))
            throw new ArgumentOutOfRangeException(nameof(majorDiameter), majorDiameter, "Diameter must be above 0.99 mm and at most 355 mm.");
        if (!(pitch > 0 && pitch <= 8))
            throw new ArgumentOutOfRangeException(nameof(pitch), pitch, "Pitch must be above zero and at most 8 mm.");
        GetExternalMinorDiameter(form, majorDiameter, pitch);

        var position = toleranceClass.Position;
        if (toleranceClass.PitchGrade == 0 || (form == MetricThreadForm.Mj
            && position is not (IsoMetricThreadPosition.InternalH or IsoMetricThreadPosition.ExternalH)))
            throw new ArgumentException("The tolerance class is invalid for the specified metric form.", nameof(toleranceClass));

        var side = toleranceClass.Side;
        var source = MetricThreadToleranceSource.Table;
        var tableDeviation = IsoMetricThreadTolerance.GetTabulatedFundamentalDeviation(pitch, position);
        var tableCrest = IsoMetricThreadTolerance.GetTabulatedCrestTolerance(pitch, side, toleranceClass.CrestGrade);
        double deviation, crestTolerance;
        if (tableDeviation is { } tabulatedDeviation && tableCrest is { } tabulatedCrest)
        {
            deviation = tabulatedDeviation;
            crestTolerance = tabulatedCrest;
        }
        else
        {
            if (IsoMetricThreadTolerance.IsTabulatedPitch(pitch))
                throw UnavailableTolerance();
            source = MetricThreadToleranceSource.Formula;
            deviation = IsoMetricThreadTolerance.GetFundamentalDeviation(pitch, position);
            crestTolerance = IsoMetricThreadTolerance.GetCrestTolerance(pitch, side, toleranceClass.CrestGrade);
        }

        double pitchTolerance;
        IsoMetricPitchToleranceCell? cell = null;
        if (IsoMetricThreadTolerance.TryGetPitchRow(majorDiameter, pitch, out var band, out var rowPitch))
        {
            var tabulatedPitch = IsoMetricThreadTolerance.ReadPitchCell(band, rowPitch, side, toleranceClass.PitchGrade)
                ?? throw UnavailableTolerance();
            cell = tabulatedPitch;
            pitchTolerance = tabulatedPitch.ToleranceMicrometres;
        }
        else
        {
            source = MetricThreadToleranceSource.Formula;
            pitchTolerance = IsoMetricThreadTolerance.GetPitchTolerance(majorDiameter, pitch, side, toleranceClass.PitchGrade);
        }

        var diameters = AssembleClassLimits(form, side, majorDiameter, pitch, deviation, pitchTolerance, crestTolerance);
        var issue = diameters.GetIssue();
        if (issue != ThreadSizeLimitIssue.None)
            throw new ArgumentException($"The class diameter limits do not describe a thread ({issue}).", nameof(pitch));
        return new(toleranceClass, diameters, deviation, pitchTolerance, crestTolerance, source,
            source == MetricThreadToleranceSource.Table ? cell?.Standing : null, cell?.Correction);
    }

    private static ThreadSizeLimits AssembleClassLimits(MetricThreadForm form, ThreadSide side, double diameter, double pitch,
        double deviation, double pitchTolerance, double crestTolerance)
    {
        var pitchDiameter = diameter - PitchDiameterFactor * pitch;
        if (form == MetricThreadForm.Mj && side == ThreadSide.External)
        {
            return new(
                new(RoundLimit(diameter - crestTolerance / 1000), RoundLimit(diameter)),
                new(RoundLimit(pitchDiameter - pitchTolerance / 1000), RoundLimit(pitchDiameter)),
                new(RoundLimit(pitchDiameter - pitchTolerance / 1000 - MjMinimumMinorFactor * pitch),
                    RoundLimit(pitchDiameter - MjMaximumMinorFactor * pitch)));
        }

        var minorDiameter = diameter - (form == MetricThreadForm.Mj ? MjInternalMinorFactor : InternalMinorFactor) * pitch;
        if (side == ThreadSide.Internal)
        {
            return new(
                new(Minimum: RoundLimit(diameter + deviation / 1000)),
                new(RoundLimit(pitchDiameter + deviation / 1000), RoundLimit(pitchDiameter + (deviation + pitchTolerance) / 1000)),
                new(RoundLimit(minorDiameter + deviation / 1000), RoundLimit(minorDiameter + (deviation + crestTolerance) / 1000)));
        }

        return new(
            new(RoundLimit(diameter + (deviation - crestTolerance) / 1000), RoundLimit(diameter + deviation / 1000)),
            new(RoundLimit(pitchDiameter + (deviation - pitchTolerance) / 1000), RoundLimit(pitchDiameter + deviation / 1000)),
            new(Maximum: RoundLimit(minorDiameter + deviation / 1000)));
    }

    private static double RoundLimit(double value) => ThreadNumberRounding.TryRoundToEven(value, 3, out var rounded)
        ? rounded : throw new ArithmeticException("The thread diameter limit cannot be rounded to three decimal places.");

    private static InvalidOperationException UnavailableTolerance() => new("The ISO 965-1 tables have no tolerance for this class and pitch.");
}
