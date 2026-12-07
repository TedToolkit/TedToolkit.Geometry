// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the metric profile sections and class groove placement in solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public static partial class MetricThreadGeometry
{
    /// <summary>Builds the axial M or MJ cutting groove for a specified side and optional standard class.</summary>
    /// <remarks>The basic crest and root follow the exact 60-degree construction. A class moves the flanks to its pitch-diameter
    /// midpoint and places the crest and root at the midpoint or within the given bounds.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The profile, dimensions or side are outside the supported range.</exception>
    /// <exception cref="ArgumentException">The class belongs to the opposite side or the resulting groove is not cuttable.</exception>
    /// <exception cref="InvalidOperationException">The M class does not have an available groove at this size.</exception>
    /// <exception cref="KeyNotFoundException">The MJ class is unavailable at this size.</exception>
    public static ThreadGroove GetGroove(MetricThreadForm form, double majorDiameter, double pitch, ThreadSide side,
        MetricThreadToleranceClass? toleranceClass = null)
    {
        GetBasicDimensions(form, majorDiameter, pitch);
        if (side is not (ThreadSide.Internal or ThreadSide.External))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");

        MetricThreadClassLimits? classLimits = toleranceClass is { } requested ? ReadGrooveClass(form, majorDiameter, pitch, side, requested) : null;

        if (!ThreadGroove.TryCreateSixtyDegree(side, majorDiameter, pitch, form == MetricThreadForm.Mj,
                out var basic, out var exactPitchDiameter, out var minor))
            throw new ArgumentException("The basic metric groove does not have finite positive radii and room for its flats.", nameof(pitch));
        if (classLimits is not { } limits)
            return basic;

        if (!basic.TryPlaceParallel(limits.Diameters, exactPitchDiameter, majorDiameter, minor, 1.0, out var groove))
            throw new ArgumentException("The midpoint of the class does not produce a cuttable metric groove.", nameof(toleranceClass));
        return groove;
    }

    private static MetricThreadClassLimits ReadGrooveClass(MetricThreadForm form, double diameter, double pitch, ThreadSide side,
        MetricThreadToleranceClass toleranceClass)
    {
        var mjClasses = MetricThreadToleranceClass.MjClasses;
        var offered = form == MetricThreadForm.M ? MetricThreadToleranceClass.Recommended.Contains(toleranceClass)
            : toleranceClass == mjClasses[0] || toleranceClass == mjClasses[diameter <= 5 ? 1 : 2];
        if (!offered)
            throw UnavailableGrooveClass(form, toleranceClass);

        MetricThreadClassLimits? unlistedLimits = null;
        if (!MetricThreadCatalogue.TryFind(form, diameter, pitch, out _))
        {
            try
            {
                unlistedLimits = GetClassLimits(form, diameter, pitch, toleranceClass);
            }
            catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException)
            {
                throw UnavailableGrooveClass(form, toleranceClass, error);
            }
        }
        if (side != toleranceClass.Side)
            throw new ArgumentException("The tolerance class belongs to the other side of the metric thread.", nameof(toleranceClass));
        return unlistedLimits ?? GetClassLimits(form, diameter, pitch, toleranceClass);
    }

    private static Exception UnavailableGrooveClass(MetricThreadForm form, MetricThreadToleranceClass toleranceClass, Exception? inner = null)
    {
        var message = $"The metric thread does not offer tolerance class {toleranceClass}.";
        return form == MetricThreadForm.M ? new InvalidOperationException(message, inner) : new KeyNotFoundException(message, inner);
    }

}
