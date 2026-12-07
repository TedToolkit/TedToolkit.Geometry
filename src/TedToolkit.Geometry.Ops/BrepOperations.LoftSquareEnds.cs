// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable entry point of solidcore-ops/src/sweep.rs::loft_with_ends.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Lofts portable planar regions with one or both end tangents perpendicular to their planes.</summary>
    /// <param name="sections">The portable curves of the closed section regions, in loft order.</param>
    /// <param name="startWeight">The positive chord-speed multiplier at the start, or null for a free tangent.</param>
    /// <param name="endWeight">The positive chord-speed multiplier at the end, or null for a free tangent.</param>
    /// <param name="capEnds">Whether to attach the end caps.</param>
    /// <param name="modelTolerance">The positive model distance for region preparation and end-plane side checks.</param>
    /// <param name="cancellationToken">Cancels section preparation and loft construction.</param>
    /// <returns>The portable loft and its boundary topology.</returns>
    /// <seealso cref="BrepPrimitives.CreateLoftWithSquareEnds"/>
    public static BrepRecord LoftWithSquareEnds(ReadOnlySpan<ImmutableArray<CurveRecord>> sections,
        double? startWeight = null, double? endWeight = null, bool capEnds = true,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        var prepared = new ImmutableArray<ICurve3d>[sections.Length];
        for (var i = 0; i < prepared.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            prepared[i] = sections[i].IsDefaultOrEmpty ? [] : [.. ReadSweepSection(sections[i].AsSpan())];
        }
        return BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateLoftWithSquareEnds(
            prepared, startWeight, endWeight, capEnds, modelTolerance, cancellationToken));
    }
}
