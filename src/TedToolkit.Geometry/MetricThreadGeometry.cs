// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the basic dimensions in solidcore/src/threads/metric.rs.

namespace TedToolkit.Geometry;

/// <summary>The profile of a standard metric thread.</summary>
public enum MetricThreadForm
{
    /// <summary>The general-purpose ISO metric M profile.</summary>
    M,
    /// <summary>The MJ profile with a controlled external root radius.</summary>
    Mj,
}

/// <summary>The basic metric thread geometry in millimetres.</summary>
/// <param name="MajorDiameter">The basic major diameter.</param>
/// <param name="Pitch">The axial length of one thread period.</param>
/// <param name="PitchDiameter">The basic pitch diameter.</param>
/// <param name="InternalMinorDiameter">The internal thread's basic minor diameter.</param>
/// <param name="ExternalMinorDiameter">The external thread's basic root diameter.</param>
/// <param name="ExternalRootRadii">The inclusive range of MJ external root radii, when applicable.</param>
public readonly record struct MetricThreadBasicDimensions(double MajorDiameter, double Pitch, double PitchDiameter,
    double InternalMinorDiameter, double ExternalMinorDiameter, (double Minimum, double Maximum)? ExternalRootRadii);

/// <summary>Computes basic dimensions and class limits for M and MJ metric threads.</summary>
public static partial class MetricThreadGeometry
{
    private const double MaximumDimension = 10_000;
    private const double PitchDiameterFactor = .649519;
    private const double InternalMinorFactor = 1.082532;
    private const double MjInternalMinorFactor = .974279;

    /// <summary>Computes the basic geometry at the specified diameter and pitch, including unlisted sizes.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The profile is unrecognized, or a dimension is nonfinite or outside the supported interval above zero through 10,000 mm.</exception>
    /// <exception cref="ArgumentException">The resulting minor diameter is nonpositive or the diameters are not strictly ordered.</exception>
    public static MetricThreadBasicDimensions GetBasicDimensions(MetricThreadForm form, double majorDiameter, double pitch)
    {
        CheckForm(form);
        CheckDimension(majorDiameter, nameof(majorDiameter));
        CheckDimension(pitch, nameof(pitch));

        var isRounded = form == MetricThreadForm.Mj;
        var externalMinor = GetExternalMinorDiameter(form, majorDiameter, pitch);

        var pitchDiameter = majorDiameter - PitchDiameterFactor * pitch;
        var internalMinor = majorDiameter - (isRounded ? MjInternalMinorFactor : InternalMinorFactor) * pitch;
        if (!(internalMinor > 0 && internalMinor < pitchDiameter && externalMinor < pitchDiameter && pitchDiameter < majorDiameter))
            throw new ArgumentException("the pitch is too fine for the diameter: the basic diameters would not be in order", nameof(pitch));

        return new(majorDiameter, pitch, pitchDiameter, internalMinor, externalMinor, isRounded ? (.15011 * pitch, .18042 * pitch) : null);
    }

    private static void CheckForm(MetricThreadForm form)
    {
        if (form is not (MetricThreadForm.M or MetricThreadForm.Mj))
            throw new ArgumentOutOfRangeException(nameof(form), form, "The metric thread form is unrecognized.");
    }

    private static double GetExternalMinorDiameter(MetricThreadForm form, double majorDiameter, double pitch)
    {
        var diameter = majorDiameter - (form == MetricThreadForm.Mj ? 1.154701 : 1.226869) * pitch;
        if (diameter <= 0)
            throw new ArgumentException("the pitch is too coarse for the diameter: the minor diameter would not be positive", nameof(pitch));
        return diameter;
    }

    private static void CheckDimension(double value, string parameter)
    {
        if (!double.IsFinite(value))
            throw new ArgumentOutOfRangeException(parameter, value, "A metric thread dimension must be finite.");
        if (value is <= 0 or > MaximumDimension)
            throw new ArgumentOutOfRangeException(parameter, value, "A metric thread dimension must be above zero and at most 10,000 mm.");
    }
}
