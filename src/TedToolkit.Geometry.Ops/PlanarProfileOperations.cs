// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the record queries in solidcore-ops/src/prism.rs and cell_grid.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Queries the exact segment definitions of portable planar profiles.</summary>
public static partial class PlanarProfileOperations
{
    /// <summary>Integrates the signed area of a portable region.</summary>
    /// <param name="region">The outer boundary and clockwise holes.</param>
    /// <returns>The signed area and bound on roundoff.</returns>
    /// <inheritdoc cref="PlanarProfileRegion.GetSignedArea" path="/exception"/>
    public static BoundedScalar GetSignedArea(PlanarProfileRegionRecord region) =>
        PlanarProfileConverter.ToKernel(region).GetSignedArea();

    /// <summary>Determines whether the portable loop contains a point by its even-odd crossings.</summary>
    /// <param name="loop">The portable boundary in traversal order.</param>
    /// <param name="point">The point to classify in profile coordinates.</param>
    /// <returns>True when contained, false when outside, and null for an unresolved boundary contact.</returns>
    /// <inheritdoc cref="PlanarProfileConverter.ToKernel(PlanarProfileLoopRecord)" path="/exception"/>
    public static bool? Contains(PlanarProfileLoopRecord loop, Coordinate2 point) =>
        PlanarProfileConverter.ToKernel(loop).Contains(new(point.X, point.Y));

    /// <summary>Assigns portable holes to the innermost counterclockwise boundaries that hold them.</summary>
    /// <param name="loops">The portable oriented boundaries.</param>
    /// <returns>The regions and their holes in input order.</returns>
    /// <inheritdoc cref="PlanarProfileRegion.GroupOrientedLoops" path="/exception"/>
    public static ImmutableArray<PlanarProfileRegionRecord> GroupOrientedLoops(ReadOnlySpan<PlanarProfileLoopRecord> loops)
    {
        var kernel = new PlanarProfileLoop[loops.Length];
        for (var i = 0; i < loops.Length; i++)
            kernel[i] = PlanarProfileConverter.ToKernel(loops[i]);
        return [.. PlanarProfileRegion.GroupOrientedLoops(kernel).Select(PlanarProfileConverter.ToRecord)];
    }
}
