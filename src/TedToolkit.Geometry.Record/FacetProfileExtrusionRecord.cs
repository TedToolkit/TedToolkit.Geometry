// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Represents SolidCore's source placement and profile extrusion. See NOTICE.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A source placement with a local Y axis equal to Z cross X.</summary>
public readonly record struct FacetPlacementRecord(Coordinate3 Origin, Coordinate3 XAxis, Coordinate3 ZAxis)
{
    /// <summary>The unchanged parent axes and origin.</summary>
    public static FacetPlacementRecord Identity => new(default, new(1, 0, 0), new(0, 0, 1));
}

/// <summary>A source polygon profile swept in its placement coordinates.</summary>
/// <param name="Outer">The outer planar boundary.</param>
/// <param name="Holes">The inner planar boundaries.</param>
/// <param name="Depth">The distance along the sweep direction in source units.</param>
/// <param name="Direction">The sweep direction in local coordinates.</param>
/// <param name="Placement">The profile's placement, or null for the identity placement.</param>
/// <param name="AnalyticRings">The analytic-circle flags for later exact reconstruction, beginning with the outer ring.</param>
public sealed record FacetProfileExtrusionRecord(
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)] ImmutableArray<Coordinate2> Outer,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)] ImmutableArray<ImmutableArray<Coordinate2>> Holes,
    double Depth, Coordinate3 Direction, FacetPlacementRecord? Placement = null,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)] ImmutableArray<bool> AnalyticRings = default);

/// <summary>Classification of the source sweep direction relative to its profile plane.</summary>
public enum FacetSweepDirection
{
    /// <summary>The direction is oblique or the source profile or direction is degenerate.</summary>
    ObliqueOrDegenerate,
    /// <summary>The sweep follows the positive local Z axis.</summary>
    PositiveNormal,
    /// <summary>The sweep follows the negative local Z axis.</summary>
    NegativeNormal,
}

/// <summary>The local sweep vector, perpendicular volume, placed bounds and direction class.</summary>
public readonly record struct FacetProfileMeasurementsRecord(Coordinate3 SweepVector, double Volume,
    FacetMeshBoundsRecord? Bounds, FacetSweepDirection Direction);
