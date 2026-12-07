// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the basic dimensions in solidcore/src/threads/unified.rs.

namespace TedToolkit.Geometry;

/// <summary>The unrounded basic geometry of a Unified thread. Linear dimensions are in inches.</summary>
/// <param name="MajorDiameter">The basic major diameter.</param>
/// <param name="Pitch">The axial length of one thread period.</param>
/// <param name="ThreadsPerInch">The reciprocal pitch.</param>
/// <param name="PitchDiameter">The basic pitch diameter.</param>
/// <param name="InternalMinorDiameter">The internal thread's basic minor diameter.</param>
/// <param name="ExternalMinorDiameter">The external thread's basic root diameter.</param>
public readonly record struct UnifiedThreadBasicDimensions(double MajorDiameter, double Pitch, double ThreadsPerInch,
    double PitchDiameter, double InternalMinorDiameter, double ExternalMinorDiameter);

/// <summary>Computes geometry for 60-degree Unified inch threads.</summary>
public static partial class UnifiedThreadGeometry
{
    private const double PitchDiameterFactor = .649519;
    private const double InternalMinorFactor = 1.082532;
    private const double ExternalMinorFactor = 1.226869;

    /// <summary>Computes the basic diameters and pitch for a listed or custom Unified thread.</summary>
    /// <param name="majorDiameter">The nominal diameter in inches.</param>
    /// <param name="threadsPerInch">The thread count per inch. Fractional counts are accepted.</param>
    /// <exception cref="ArgumentOutOfRangeException">An input is nonfinite, nonpositive or greater than 1,000.</exception>
    /// <exception cref="ArgumentException">The pitch is too coarse to produce a positive minor diameter.</exception>
    public static UnifiedThreadBasicDimensions GetBasicDimensions(double majorDiameter, double threadsPerInch)
    {
        if (!IsSupportedDimension(majorDiameter))
            throw new ArgumentOutOfRangeException(nameof(majorDiameter), majorDiameter, "The diameter in inches must be above zero and at most 1,000.");
        if (!IsSupportedDimension(threadsPerInch))
            throw new ArgumentOutOfRangeException(nameof(threadsPerInch), threadsPerInch, "The number of threads per inch must be above zero and at most 1,000.");

        var pitch = 1 / threadsPerInch;
        var externalMinor = majorDiameter - ExternalMinorFactor * pitch;
        if (externalMinor <= 0)
            throw new ArgumentException("The pitch is too coarse to produce a positive minor diameter.", nameof(threadsPerInch));

        return new(majorDiameter, pitch, threadsPerInch, majorDiameter - PitchDiameterFactor * pitch,
            majorDiameter - InternalMinorFactor * pitch, externalMinor);
    }

    internal static bool IsSupportedDimension(double value) => value is > 0 and <= 1_000;

    internal static (UnifiedThreadBasicDimensions Basic, UnifiedThreadSize? Listed) ResolveCatalogueThread(
        double majorDiameter, double threadsPerInch, UnifiedThreadSeries series)
    {
        CheckSeries(series);
        var basic = GetBasicDimensions(majorDiameter, threadsPerInch);
        if (UnifiedThreadCatalogue.TryFind(majorDiameter, threadsPerInch, out var listed))
        {
            if (listed.Series == series)
                return (listed.GetBasicDimensions(), listed);
        }
        else if (series == UnifiedThreadSeries.Uns)
        {
            return (basic, null);
        }
        throw new InvalidOperationException("The nominal size does not belong to the Unified series.");
    }
}
