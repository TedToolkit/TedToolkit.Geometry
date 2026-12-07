// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts metric tap-drill rules in solidcore/src/threads/tap_drills.rs and catalogue.rs.

namespace TedToolkit.Geometry;

/// <summary>The source of the default tap-drill diameter for a metric thread.</summary>
public enum MetricThreadTapDrillSource
{
    /// <summary>The ISO 2306 table of coarse metric threads.</summary>
    IsoCoarseTable,
    /// <summary>The ISO 2306 table of fine metric threads.</summary>
    IsoFineTable,
    /// <summary>The ISO 2306 rule applied to a size outside the tables.</summary>
    IsoRule,
    /// <summary>The basic internal minor diameter rounded to one thousandth of a millimetre.</summary>
    BasicMinorDiameter,
}

/// <summary>The recommended tap-drill diameter in millimetres and its source.</summary>
public readonly record struct MetricThreadTapDrill(double Diameter, MetricThreadTapDrillSource Source);

public static partial class MetricThreadGeometry
{
    private const double FullThreadDepthOnDiameter = 1.299038;

    /// <summary>Computes the tap-drill diameter in millimetres using the ISO 2306 rule for an M thread.</summary>
    /// <remarks>From a pitch of 0.5 mm, the rule rounds the pitch to the nearest tenth before subtraction, with ties to even.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The diameter or pitch is outside the supported numeric range.</exception>
    /// <exception cref="ArgumentException">The dimensions do not make an M thread or do not match whole hundredths of a millimetre.</exception>
    public static double GetIsoTapDrillDiameter(double majorDiameter, double pitch)
    {
        GetBasicDimensions(MetricThreadForm.M, majorDiameter, pitch);
        return TryGetIsoTapDrillDiameter(majorDiameter, pitch, out var drill)
            ? drill
            : throw new ArgumentException("The ISO tap-drill rule requires positive dimensions in whole hundredths of a millimetre.", nameof(pitch));
    }

    /// <summary>Gets the default tap-drill diameter and identifies its source.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The form, diameter or pitch is outside the supported range.</exception>
    /// <exception cref="ArgumentException">The resulting thread or drill diameter is not positive.</exception>
    public static MetricThreadTapDrill GetDefaultTapDrill(MetricThreadForm form, double majorDiameter, double pitch) =>
        ReadDefaultTapDrill(form, GetBasicDimensions(form, majorDiameter, pitch));

    /// <summary>Gets the ordered tap-drill diameter range in millimetres with an optional internal tolerance class.</summary>
    /// <remarks>Without a class, the range spans the basic internal minor diameter and the recommended tap drill.</remarks>
    /// <exception cref="ArgumentException">The class is external or the requested thread is geometrically invalid.</exception>
    /// <exception cref="KeyNotFoundException">The supplied internal class is not available at this size.</exception>
    public static (double Minimum, double Maximum) GetTapDrillRange(MetricThreadForm form, double majorDiameter, double pitch,
        MetricThreadToleranceClass? toleranceClass = null)
    {
        if (toleranceClass is { Side: ThreadSide.External })
            throw new ArgumentException("A tapped hole requires an internal tolerance class.", nameof(toleranceClass));
        var basic = GetBasicDimensions(form, majorDiameter, pitch);
        var drill = ReadDefaultTapDrill(form, basic);
        if (toleranceClass is { } requested)
        {
            if (form == MetricThreadForm.Mj && requested != MetricThreadToleranceClass.MjClasses[majorDiameter <= 5 ? 1 : 2]
                || form == MetricThreadForm.M && !MetricThreadCatalogue.TryFind(form, majorDiameter, pitch, out _)
                    && !MetricThreadToleranceClass.Recommended.Contains(requested))
                throw new KeyNotFoundException($"The metric thread does not offer tolerance class {requested}.");
            var bounds = GetClassLimits(form, majorDiameter, pitch, requested).Diameters.Minor;
            if (bounds.Minimum is { } minimum && bounds.Maximum is { } maximum)
                return (minimum, maximum);
        }
        return (Math.Min(basic.InternalMinorDiameter, drill.Diameter), Math.Max(basic.InternalMinorDiameter, drill.Diameter));
    }

    /// <summary>Gets the unrounded percentage of thread left by a hole in a 60-degree thread profile.</summary>
    /// <param name="majorDiameter">The thread's major diameter in the same unit as the other dimensions.</param>
    /// <param name="holeDiameter">The diameter of the hole.</param>
    /// <param name="pitch">The thread pitch.</param>
    /// <exception cref="ArgumentOutOfRangeException">A supplied dimension lies outside the supported numeric range.</exception>
    /// <exception cref="ArgumentException">The hole lies outside the profile or the full-depth minor diameter is nonpositive.</exception>
    public static double GetThreadPercentage(double majorDiameter, double holeDiameter, double pitch)
    {
        CheckDimension(majorDiameter, nameof(majorDiameter));
        CheckDimension(holeDiameter, nameof(holeDiameter));
        CheckDimension(pitch, nameof(pitch));
        if (holeDiameter >= majorDiameter)
            throw new ArgumentException("The hole must be smaller than the major diameter.", nameof(holeDiameter));
        var depthOnDiameter = FullThreadDepthOnDiameter * pitch;
        var full = majorDiameter - depthOnDiameter;
        if (full <= 0)
            throw new ArgumentException("The full-depth minor diameter must be positive.", nameof(pitch));
        if (holeDiameter < full)
            throw new ArgumentException("The hole lies below the root of the basic thread profile.", nameof(holeDiameter));
        return (majorDiameter - holeDiameter) / depthOnDiameter * 100;
    }

    private static MetricThreadTapDrill ReadDefaultTapDrill(MetricThreadForm form, MetricThreadBasicDimensions basic)
    {
        if (form == MetricThreadForm.M && TryGetIsoTapDrillDiameter(basic.MajorDiameter, basic.Pitch, out var isoDrill))
        {
            var source = MetricThreadTapDrillSource.IsoRule;
            if (MetricThreadCatalogue.TryFind(form, basic.MajorDiameter, basic.Pitch, out var listed))
            {
                source = listed.Series switch
                {
                    MetricThreadSeries.Coarse when listed.DiameterHundredths <= 5600 => MetricThreadTapDrillSource.IsoCoarseTable,
                    MetricThreadSeries.Fine when listed.PitchHundredths >= 35 && listed.DiameterHundredths <= 5200 => MetricThreadTapDrillSource.IsoFineTable,
                    _ => MetricThreadTapDrillSource.IsoRule,
                };
            }
            return new(isoDrill, source);
        }

        var roundedMinor = Math.Round(basic.InternalMinorDiameter * 1000, MidpointRounding.AwayFromZero) / 1000;
        if (roundedMinor <= 0)
            throw new ArgumentException("The drill diameter must be positive.", "pitch");
        return new(roundedMinor, MetricThreadTapDrillSource.BasicMinorDiameter);
    }

    private static bool TryGetIsoTapDrillDiameter(double majorDiameter, double pitch, out double drill)
    {
        drill = 0;
        var diameterHundredths = ThreadNumberRounding.MatchPositiveHundredths(majorDiameter);
        var pitchHundredths = ThreadNumberRounding.MatchPositiveHundredths(pitch);
        if (diameterHundredths == 0 || pitchHundredths == 0)
            return false;
        var roundedPitch = pitchHundredths;
        if (pitchHundredths >= 50)
        {
            var tenths = Math.DivRem(pitchHundredths, 10, out var remainder);
            if (remainder > 5 || remainder == 5 && tenths % 2 != 0)
                tenths++;
            roundedPitch = tenths * 10;
        }
        drill = (diameterHundredths - roundedPitch) / 100.0;
        return drill > 0;
    }
}
