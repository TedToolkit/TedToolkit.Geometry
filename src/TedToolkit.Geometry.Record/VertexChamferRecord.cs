// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the prepared-corner data in solidcore-ops/src/vertex_chamfer.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>An incident edge identifier and the far point of a straight edge.</summary>
public readonly record struct VertexChamferEdgeRecord(int Edge, Coordinate3? FarEnd);

/// <summary>The distances along the edges in the planner's axis order.</summary>
public readonly record struct VertexChamferDistancesRecord(double First, double Second, double Third);

/// <summary>A prepared vertex chamfer request in portable coordinates.</summary>
public readonly record struct VertexChamferCornerRecord(int Vertex, Coordinate3 Pick, Coordinate3 Location,
    ImmutableArray<VertexChamferEdgeRecord> Edges, VertexChamferDistancesRecord Distances);

/// <summary>A plane with the convention <c>Normal · p ≤ Offset</c> for its half-space.</summary>
public readonly record struct VertexChamferPlaneRecord(Coordinate3 Normal, double Offset);

/// <summary>A vertex cut, its tool's planes and the expected area and volume.</summary>
public readonly record struct VertexChamferCutRecord(int Vertex, ImmutableArray<int> Edges, ImmutableArray<Coordinate3> Points,
    VertexChamferPlaneRecord Plane, ImmutableArray<VertexChamferPlaneRecord> Tool, double Volume, double Area);

/// <summary>The first reason a portable vertex chamfer request was refused.</summary>
public enum VertexChamferRefusalKindRecord
{
    /// <summary>The plan succeeded.</summary>
    None,
    /// <summary>The pick misses its prepared vertex or the reach is invalid.</summary>
    NoVertex,
    /// <summary>A vertex identifier was supplied twice.</summary>
    Twice,
    /// <summary>The vertex has an incident edge count other than three.</summary>
    NotThreeEdges,
    /// <summary>An incident edge is curved or closed.</summary>
    Curved,
    /// <summary>The distance along an edge must be finite and positive.</summary>
    Distance,
    /// <summary>The cut reaches or passes the far end of its edge.</summary>
    TooLong,
    /// <summary>The incident directions fail to bound a spatial corner.</summary>
    Flat,
    /// <summary>Two cuts meet on a shared edge.</summary>
    Overlap,
}

/// <summary>The diagnostic and available measurements of a refused portable chamfer.</summary>
public readonly record struct VertexChamferRefusalRecord(VertexChamferRefusalKindRecord Kind, Coordinate3? Vertex, Coordinate3? Pick,
    Coordinate3? OtherVertex, int? EdgeCount, double? Distance, double? OtherDistance, double? EdgeLength);
