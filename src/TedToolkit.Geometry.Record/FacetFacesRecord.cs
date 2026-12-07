// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Represents the polygons of SolidCore's faceted_exchange/faces.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>An outer ring and oppositely wound hole rings over a facet face set's points.</summary>
/// <param name="Outer">The vertex indices in counterclockwise order as seen from the front.</param>
/// <param name="Holes">The vertex indices of each hole in clockwise order as seen from the front.</param>
public sealed record FacetPolygonRecord(ImmutableArray<uint> Outer, ImmutableArray<ImmutableArray<uint>> Holes);

/// <summary>Oriented planar polygons recovered from source facets.</summary>
/// <param name="Points">The original positions in order of first use by the polygons.</param>
/// <param name="Polygons">The polygons in source region order.</param>
public sealed record FacetFacesRecord(ImmutableArray<Coordinate3> Points, ImmutableArray<FacetPolygonRecord> Polygons)
{
    /// <summary>Returns whether each polygon is a triangle without holes. An empty set returns true.</summary>
    public bool AllTriangles() => Polygons.IsDefaultOrEmpty ||
        Polygons.All(polygon => polygon.Outer.Length == 3 && polygon.Holes.IsDefaultOrEmpty);
}

/// <summary>The reason why planar facet recovery could not produce a result.</summary>
public enum FacetFaceRefusalRecord
{
    /// <summary>Recovery succeeded.</summary>
    None,
    /// <summary>The precision is nonpositive, nonfinite or too small to yield a positive planar tolerance.</summary>
    Precision,
    /// <summary>A valid input triangle references a nonfinite position.</summary>
    Coordinate,
}
