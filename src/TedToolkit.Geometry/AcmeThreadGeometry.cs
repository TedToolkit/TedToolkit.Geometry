// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the basic dimensions in solidcore/src/threads/acme.rs.

namespace TedToolkit.Geometry;

/// <summary>The unrounded basic dimensions of an Acme-family thread in inches.</summary>
/// <param name="MajorDiameter">The nominal major diameter.</param>
/// <param name="Pitch">The axial pitch.</param>
/// <param name="Height">The basic thread height measured radially.</param>
/// <param name="PitchDiameter">The basic pitch diameter.</param>
/// <param name="MinorDiameter">The basic minor diameter.</param>
public readonly record struct AcmeThreadBasicDimensions(double MajorDiameter, double Pitch, double Height, double PitchDiameter, double MinorDiameter);

/// <summary>Computes Acme-family thread geometry.</summary>
public static partial class AcmeThreadGeometry
{
    /// <summary>Gets the basic diameters and height for a listed or unlisted Acme thread.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The series or either numeric dimension is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The pitch is too coarse to produce a positive minor diameter.</exception>
    public static AcmeThreadBasicDimensions GetBasicDimensions(AcmeThreadSeries series, double majorDiameter, double threadsPerInch)
    {
        var heightFactor = series switch
        {
            AcmeThreadSeries.GeneralPurpose or AcmeThreadSeries.SanitaryFitting => .5,
            AcmeThreadSeries.Stub => .3,
            _ => throw new ArgumentOutOfRangeException(nameof(series), series, "The Acme series is unrecognized."),
        };
        if (majorDiameter is not (> 0 and <= 100))
            throw new ArgumentOutOfRangeException(nameof(majorDiameter), majorDiameter, "The major diameter in inches must be above zero and at most 100.");
        if (!UnifiedThreadGeometry.IsSupportedDimension(threadsPerInch))
            throw new ArgumentOutOfRangeException(nameof(threadsPerInch), threadsPerInch, "The thread count must be above zero and at most 1,000 per inch.");

        var pitch = 1 / threadsPerInch;
        var height = heightFactor * pitch;
        var minor = majorDiameter - 2 * height;
        if (minor <= 0)
            throw new ArgumentException("The pitch is too coarse to produce a positive minor diameter.", nameof(threadsPerInch));
        return new(majorDiameter, pitch, height, majorDiameter - height, minor);
    }
}
