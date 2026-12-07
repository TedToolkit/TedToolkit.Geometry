// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the custom groove entry point in solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public sealed partial class CustomThread
{
    /// <summary>Creates the basic groove between the teeth on the selected side of the thread pair.</summary>
    /// <returns>True when there is room for the root and crest flats. Otherwise the refusal describes the invalid groove.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The thread side is unrecognized.</exception>
    public bool TryGetGroove(ThreadSide side, out ThreadGroove groove, out CustomThreadRefusal refusal)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side));

        var dimensions = Dimensions;
        var (pressure, clearance) = FlankAnglesDegrees ?? (0, 0);
        pressure = double.DegreesToRadians(pressure);
        clearance = double.DegreesToRadians(clearance);
        var internalSide = side == ThreadSide.Internal;
        var crest = internalSide ? dimensions.InternalMinorDiameter : dimensions.MajorDiameter;
        var root = internalSide ? dimensions.InternalRootDiameter : dimensions.ExternalRootDiameter;
        var engagement = (dimensions.MajorDiameter - dimensions.InternalMinorDiameter) / 2;
        if (ThreadGroove.TryCreateParallel(side, internalSide ? clearance : pressure, internalSide ? pressure : clearance, crest,
            dimensions.PitchDiameter, root, engagement, dimensions.Pitch, out groove))
        {
            refusal = default;
            return true;
        }

        refusal = Invalid("the thread's basic groove would not be a groove: the pitch is too fine for its clearances");
        return false;
    }
}
