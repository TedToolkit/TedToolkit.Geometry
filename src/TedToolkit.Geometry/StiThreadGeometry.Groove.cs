// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the STI cutting profile and class placement in solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public static partial class StiThreadGeometry
{
    /// <summary>Builds the basic or class-modelled STI cutting groove in millimetres.</summary>
    /// <remarks>The standards define an internal threaded hole. The basic external counterpart describes the same 60-degree profile on a shaft.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The supplied side or class is unrecognized.</exception>
    /// <exception cref="ArgumentException">A class was requested on the external side, or the geometry cannot produce a cuttable groove.</exception>
    /// <exception cref="KeyNotFoundException">The metric STI catalogue gives no class limits.</exception>
    public static ThreadGroove GetGroove(StiThreadSize size, ThreadSide side, StiThreadClass? toleranceClass = null)
    {
        if (side is not (ThreadSide.Internal or ThreadSide.External))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");

        StiThreadClassLimits? limits = null;
        if (toleranceClass is { } requested)
        {
            if (requested is not (StiThreadClass.B2 or StiThreadClass.B3))
                throw new ArgumentOutOfRangeException(nameof(toleranceClass), requested, "The STI tolerance class is unrecognized.");
            if (size.Unit != StiThreadUnit.Inch)
                throw new KeyNotFoundException("The metric STI catalogue gives no fit classes.");
            if (side != ThreadSide.Internal)
                throw new ArgumentException("An STI fit class applies to the internal thread.", nameof(toleranceClass));
            limits = size.GetClassLimits(requested);
        }

        var unitScale = size.Unit == StiThreadUnit.Inch ? 25.4 : 1.0;
        var dimensions = size.GetBasicDimensions();
        var major = dimensions.MajorDiameter * unitScale;
        var pitch = dimensions.Pitch * unitScale;
        if (!ThreadGroove.TryCreateSixtyDegree(side, major, pitch, controlledRoot: false, out var basic, out var pitchDiameter, out var internalMinor))
            throw new ArgumentException("The basic STI thread does not have a cuttable groove.", nameof(size));
        if (limits is null)
            return basic;
        if (!basic.TryPlaceParallel(limits.Diameters, pitchDiameter, major, internalMinor, unitScale, out var modelled))
            throw new ArgumentException("The midpoint of the class does not produce a cuttable STI thread groove.", nameof(toleranceClass));
        return modelled;
    }
}
