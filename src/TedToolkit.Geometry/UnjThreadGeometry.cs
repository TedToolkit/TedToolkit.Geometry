// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the basic UNJ dimensions in solidcore/src/threads/unj.rs.

namespace TedToolkit.Geometry;

/// <summary>The unrounded geometry of a UNJ inch thread.</summary>
/// <param name="MajorDiameter">The basic major diameter in inches.</param>
/// <param name="Pitch">The axial thread period in inches.</param>
/// <param name="ThreadsPerInch">The reciprocal pitch.</param>
/// <param name="PitchDiameter">The basic pitch diameter in inches.</param>
/// <param name="InternalMinorDiameter">The internal thread's basic minor diameter in inches.</param>
/// <param name="ExternalMinorDiameter">The external thread's basic root diameter in inches.</param>
/// <param name="ExternalRootRadii">The allowed radius range of the external root in inches.</param>
public readonly record struct UnjThreadBasicDimensions(double MajorDiameter, double Pitch, double ThreadsPerInch, double PitchDiameter,
    double InternalMinorDiameter, double ExternalMinorDiameter, (double Minimum, double Maximum) ExternalRootRadii);

/// <summary>Computes UNJ inch-thread geometry and MIL-S-8879C fit.</summary>
public static partial class UnjThreadGeometry
{
    /// <summary>Computes basic diameters and the external root radius range for listed or custom UNJ dimensions.</summary>
    /// <exception cref="ArgumentOutOfRangeException">An input is nonfinite, nonpositive or greater than 1,000.</exception>
    /// <exception cref="ArgumentException">The pitch cannot produce a positive root using the Unified tolerance basis.</exception>
    public static UnjThreadBasicDimensions GetBasicDimensions(double majorDiameter, double threadsPerInch)
    {
        var basic = UnifiedThreadGeometry.GetBasicDimensions(majorDiameter, threadsPerInch);
        var pitch = basic.Pitch;
        return new(majorDiameter, pitch, threadsPerInch, basic.PitchDiameter, majorDiameter - .974279 * pitch,
            majorDiameter - 1.154701 * pitch, (.15011 * pitch, .18042 * pitch));
    }
}
