// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Acme profile and class placement in solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public static partial class AcmeThreadGeometry
{
    /// <summary>Builds a basic or class-modelled Acme cutting groove in millimetres.</summary>
    /// <exception cref="ArgumentOutOfRangeException">An input dimension, series, side or class is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The thread cannot produce a cuttable groove.</exception>
    /// <exception cref="InvalidOperationException">A sanitary fitting cutter was requested.</exception>
    /// <exception cref="KeyNotFoundException">The requested class is unavailable for the size.</exception>
    public static ThreadGroove GetGroove(AcmeThreadSeries series, double majorDiameter, double threadsPerInch, ThreadSide side,
        AcmeThreadClass? toleranceClass = null)
    {
        const double inchToMillimetre = 25.4;
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
        if (series == AcmeThreadSeries.SanitaryFitting)
            throw new InvalidOperationException("The sanitary fitting cutter is unavailable.");

        var dimensions = GetBasicDimensions(series, majorDiameter, threadsPerInch);
        var listed = AcmeThreadCatalogue.TryFind(series, majorDiameter, threadsPerInch, out var size);
        if (listed)
            dimensions = size.GetBasicDimensions();

        AcmeThreadClassLimits? limits = null;
        if (toleranceClass is { } requested)
        {
            if ((uint)requested > (uint)AcmeThreadClass.Sanitary)
                throw new ArgumentOutOfRangeException(nameof(toleranceClass), requested, "The Acme tolerance class is unrecognized.");
            if (listed ? !size.GetAvailableClasses().Contains(requested) :
                !AcmeThreadClasses.IsInSeries(requested, series) || (AcmeThreadClasses.IsCentralizing(requested) && majorDiameter < .5))
                throw new KeyNotFoundException("The Acme size does not offer the requested class.");

            try
            {
                var count = listed ? size.ThreadsPerInch : threadsPerInch;
                limits = GetClassLimits(series, dimensions.MajorDiameter, count, requested, side);
            }
            catch (Exception error) when (!listed && (error is ArgumentException or ArithmeticException))
            {
                throw new KeyNotFoundException("The custom Acme size does not offer the requested class.", error);
            }
        }

        var diameter = dimensions.MajorDiameter * inchToMillimetre;
        var minor = dimensions.MinorDiameter * inchToMillimetre;
        var pitchDiameter = dimensions.PitchDiameter * inchToMillimetre;
        var pitch = dimensions.Pitch * inchToMillimetre;
        var clearance = GetCrestClearance(listed ? size.ThreadsPerInch : threadsPerInch) * inchToMillimetre;
        var (crest, root) = side == ThreadSide.Internal ? (minor, diameter + clearance) : (diameter, minor - clearance);
        var flank = double.DegreesToRadians(14.5);
        if (!ThreadGroove.TryCreateParallel(side, flank, flank, crest, pitchDiameter, root, (diameter - minor) / 2, pitch, out var basic))
            throw new ArgumentException("The basic Acme groove has insufficient room for its flats.", nameof(threadsPerInch));
        if (limits is null)
            return basic;
        if (!basic.TryPlaceParallel(limits.Diameters, pitchDiameter, diameter, minor, inchToMillimetre, out var modelled))
            throw new ArgumentException("The midpoint of the class does not produce a cuttable Acme groove.", nameof(toleranceClass));
        return modelled;
    }
}
