// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Unified cutting profile and class placement in solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public static partial class UnifiedThreadGeometry
{
    private const double MillimetresPerInch = 25.4;

    /// <summary>Builds a 60-degree Unified cutting groove for a listed thread or a custom UNS size.</summary>
    /// <param name="majorDiameter">The nominal major diameter in inches.</param>
    /// <param name="threadsPerInch">The thread count per inch.</param>
    /// <param name="series">The listed thread's series, or UNS for custom sizes.</param>
    /// <param name="side">The side that the groove cuts.</param>
    /// <param name="toleranceClass">The class to model at its midpoints, or null for the basic groove.</param>
    /// <returns>The groove's radii and pitch in millimetres, with angles in radians.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An input dimension, series, side, or class is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The class belongs to the opposite side, or the geometry leaves no cuttable groove.</exception>
    /// <exception cref="InvalidOperationException">The size does not belong to the requested series.</exception>
    /// <exception cref="KeyNotFoundException">The size does not offer the requested class.</exception>
    public static ThreadGroove GetGroove(double majorDiameter, double threadsPerInch, UnifiedThreadSeries series, ThreadSide side,
        UnifiedThreadClass? toleranceClass = null)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");

        var (basic, listed) = ResolveCatalogueThread(majorDiameter, threadsPerInch, series);

        UnifiedThreadClassLimits? limits = null;
        if (toleranceClass is { } requested)
        {
            var classSide = UnifiedThreadClasses.GetSide(requested);
            var offered = listed is { } size ? size.GetAvailableClasses().Contains(requested)
                : requested is not (UnifiedThreadClass.A1 or UnifiedThreadClass.B1);
            if (!offered)
                throw new KeyNotFoundException("The Unified thread does not offer this class.");
            if (listed is null)
            {
                try
                {
                    limits = GetClassLimits(basic.MajorDiameter, basic.ThreadsPerInch, series, requested);
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException)
                {
                    throw new KeyNotFoundException("The Unified thread does not offer this class at its custom size.", error);
                }
            }
            if (classSide != side)
                throw new ArgumentException("The tolerance class belongs to the other side of the Unified thread.", nameof(toleranceClass));
            limits ??= GetClassLimits(basic.MajorDiameter, basic.ThreadsPerInch, series, requested);
        }

        var major = basic.MajorDiameter * MillimetresPerInch;
        var pitch = basic.Pitch * MillimetresPerInch;
        if (!ThreadGroove.TryCreateSixtyDegree(side, major, pitch, controlledRoot: false, out var groove, out var pitchDiameter, out var minor))
            throw new ArgumentException("The basic Unified thread does not have finite positive radii and room for its flats.", nameof(threadsPerInch));
        if (limits is null)
            return groove;
        if (!groove.TryPlaceParallel(limits.Limits, pitchDiameter, major, minor, MillimetresPerInch, out var modelled))
            throw new ArgumentException("The midpoint of the class does not produce a cuttable Unified thread groove.", nameof(toleranceClass));
        return modelled;
    }
}
