// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts UNJ's shared 60-degree polygon and class placement in solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public static partial class UnjThreadGeometry
{
    /// <summary>Builds a UNJ cutting groove for a listed size and an optional MIL-S-8879C class.</summary>
    /// <remarks>The exact 60-degree profile uses straight flanks and sets each side's root from the UNJ section.</remarks>
    /// <returns>The cutting groove in millimetres with flank angles in radians.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The size, side or tolerance class is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The class belongs to the opposite side, or the geometry cannot produce a cuttable groove.</exception>
    public static ThreadGroove GetGroove(UnjThreadSize size, ThreadSide side, UnjThreadClass? toleranceClass = null)
    {
        const double millimetresPerInch = 25.4;
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");

        UnjThreadClassLimits? limits = null;
        if (toleranceClass is { } requested)
        {
            var classSide = requested switch
            {
                UnjThreadClass.A3 => ThreadSide.External,
                UnjThreadClass.B3 => ThreadSide.Internal,
                _ => throw new ArgumentOutOfRangeException(nameof(toleranceClass), requested, "The UNJ tolerance class is unrecognized."),
            };
            if (classSide != side)
                throw new ArgumentException("The tolerance class belongs to the other side of the UNJ thread.", nameof(toleranceClass));
            limits = size.GetClassLimits(requested);
        }

        var dimensions = size.GetBasicDimensions();
        var major = dimensions.MajorDiameter * millimetresPerInch;
        var pitch = dimensions.Pitch * millimetresPerInch;
        if (!ThreadGroove.TryCreateSixtyDegree(side, major, pitch, controlledRoot: true, out var basic, out var pitchDiameter, out var internalMinor))
            throw new ArgumentException("The basic UNJ thread does not have a cuttable groove.", nameof(size));
        if (limits is null)
            return basic;
        if (!basic.TryPlaceParallel(limits.Limits, pitchDiameter, major, internalMinor, millimetresPerInch, out var modelled))
            throw new ArgumentException("The midpoint of the class does not produce a cuttable UNJ thread groove.", nameof(toleranceClass));
        return modelled;
    }
}
