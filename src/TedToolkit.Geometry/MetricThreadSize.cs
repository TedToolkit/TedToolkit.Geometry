// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts listed M and MJ thread sizes from solidcore/src/threads/metric.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A standard series of metric thread sizes.</summary>
public enum MetricThreadSeries
{
    /// <summary>ISO metric coarse pitch.</summary>
    Coarse,
    /// <summary>ISO metric fine pitch.</summary>
    Fine,
    /// <summary>MJ fastener threads.</summary>
    MjFastener,
    /// <summary>MJ screw threads.</summary>
    MjScrew,
}

/// <summary>A listed metric thread size held in exact hundredths of a millimetre.</summary>
public readonly record struct MetricThreadSize
{
    internal MetricThreadSize(MetricThreadSeries series, int diameterHundredths, int pitchHundredths)
    {
        Series = series;
        DiameterHundredths = diameterHundredths;
        PitchHundredths = pitchHundredths;
    }

    /// <summary>The series that contains this size.</summary>
    public MetricThreadSeries Series { get; }

    /// <summary>The nominal thread profile.</summary>
    public MetricThreadForm Form => MetricThreadCatalogue.GetForm(Series);

    /// <summary>The nominal major diameter in hundredths of a millimetre.</summary>
    public int DiameterHundredths { get; }

    /// <summary>The pitch in hundredths of a millimetre.</summary>
    public int PitchHundredths { get; }

    /// <summary>The nominal major diameter in millimetres.</summary>
    public double MajorDiameter => DiameterHundredths / 100.0;

    /// <summary>The pitch in millimetres.</summary>
    public double Pitch => PitchHundredths / 100.0;

    /// <summary>Gets the basic diameters and the external root radius range, when applicable.</summary>
    public MetricThreadBasicDimensions GetBasicDimensions() => MetricThreadGeometry.GetBasicDimensions(Form, MajorDiameter, Pitch);

    /// <summary>Gets the diameter limits for the supplied class at this size.</summary>
    public MetricThreadClassLimits GetClassLimits(MetricThreadToleranceClass toleranceClass) =>
        MetricThreadGeometry.GetClassLimits(Form, MajorDiameter, Pitch, toleranceClass);

    /// <summary>Gets the standard tolerance classes applicable to this size.</summary>
    public ImmutableArray<MetricThreadToleranceClass> GetAvailableClasses()
    {
        if (Form == MetricThreadForm.Mj)
        {
            var classes = MetricThreadToleranceClass.MjClasses;
            return [classes[0], classes[DiameterHundredths <= 500 ? 1 : 2]];
        }
        var available = ImmutableArray.CreateBuilder<MetricThreadToleranceClass>();
        foreach (var toleranceClass in MetricThreadToleranceClass.Recommended)
        {
            try
            {
                GetClassLimits(toleranceClass);
                available.Add(toleranceClass);
            }
            catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException)
            {
                // These failures mean the recommended class does not apply to this size.
            }
        }
        return available.ToImmutable();
    }

    /// <summary>Formats a metric designation and omits the implicit pitch of a coarse thread.</summary>
    public override string ToString()
    {
        if (DiameterHundredths == 0)
            return string.Empty;
        var diameter = MajorDiameter.ToString("0.##", CultureInfo.InvariantCulture);
        if (Series == MetricThreadSeries.Coarse)
            return $"M{diameter}";
        var prefix = Form == MetricThreadForm.M ? "M" : "MJ";
        var pitch = Pitch.ToString("0.##", CultureInfo.InvariantCulture);
        return $"{prefix}{diameter}x{pitch}";
    }
}
