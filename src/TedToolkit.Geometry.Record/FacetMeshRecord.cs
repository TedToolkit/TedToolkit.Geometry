// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Represents the source mesh shape in SolidCore's faceted_exchange/mesh.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>An indexed triangle mesh in source coordinates.</summary>
/// <param name="Positions">The original mesh positions.</param>
/// <param name="Triangles">The oriented triangles indexing <paramref name="Positions"/>.</param>
public sealed record FacetMeshRecord(ImmutableArray<Coordinate3> Positions, ImmutableArray<FacetTriangleRecord> Triangles)
{
    /// <summary>Appends the points and triangles of a second mesh with their own point indices.</summary>
    /// <param name="other">The mesh to add after this mesh.</param>
    /// <returns>The combined mesh in input order.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="other"/> is null.</exception>
    /// <exception cref="OverflowException">An appended triangle's adjusted index exceeds the unsigned index range.</exception>
    public FacetMeshRecord Append(FacetMeshRecord other)
    {
        ArgumentNullException.ThrowIfNull(other);
        var positions = Positions.IsDefault ? ImmutableArray<Coordinate3>.Empty : Positions;
        var triangles = Triangles.IsDefault ? ImmutableArray<FacetTriangleRecord>.Empty : Triangles;
        var offset = (uint)positions.Length;
        return new(positions.AddRange(other.Positions.AsSpan()), triangles.AddRange(other.Triangles.IsDefault ? [] :
            other.Triangles.Select(t => new FacetTriangleRecord(checked(t.A + offset), checked(t.B + offset), checked(t.C + offset)))));
    }

    /// <summary>Evaluates a mapping at each original position and retains the triangle connectivity.</summary>
    /// <param name="map">The position mapping.</param>
    /// <exception cref="ArgumentNullException"><paramref name="map"/> is null.</exception>
    public FacetMeshRecord MapPositions(Func<Coordinate3, Coordinate3> map)
    {
        ArgumentNullException.ThrowIfNull(map);
        return this with { Positions = Positions.IsDefault ? [] : [.. Positions.Select(map)] };
    }

    /// <summary>Returns a mesh with each triangle's winding reversed.</summary>
    public FacetMeshRecord WithReversedOrientation() =>
        this with { Triangles = Triangles.IsDefault ? [] : [.. Triangles.Select(t => new FacetTriangleRecord(t.A, t.C, t.B))] };
}

/// <summary>The opposite corners of the smallest axis-aligned box enclosing the source positions.</summary>
public readonly record struct FacetMeshBoundsRecord(Coordinate3 Min, Coordinate3 Max);

/// <summary>The signed integral, area, center, bounds and edge balance of a source triangle mesh.</summary>
/// <param name="SignedVolume">The signed tetrahedral volume sum about the first original point.</param>
/// <param name="Area">The area of the valid triangles.</param>
/// <param name="Center">The enclosed volume's center, or the arithmetic point mean for negligible volume.</param>
/// <param name="Bounds">The point bounds, or null for an empty position list.</param>
/// <param name="IsClosed">Whether the quantized triangle edges balance in opposite directions.</param>
public readonly record struct FacetMeshMeasurementsRecord(double SignedVolume, double Area, Coordinate3 Center,
    FacetMeshBoundsRecord? Bounds, bool IsClosed);
