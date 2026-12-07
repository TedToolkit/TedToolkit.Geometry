// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the prepared-corner conversion in solidcore-ops/src/vertex_chamfer.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts prepared vertex chamfers between portable and geometric values.</summary>
public static class VertexChamferConverter
{
    /// <summary>Reads a prepared corner and its incident edges.</summary>
    public static VertexChamferCorner ToKernel(VertexChamferCornerRecord corner) =>
        new(corner.Vertex, Read(corner.Pick), Read(corner.Location), corner.Edges.IsDefault ? [] :
            [.. corner.Edges.Select(e => new VertexChamferEdge(e.Edge, e.FarEnd is { } p ? Read(p) : null))],
            new(corner.Distances.First, corner.Distances.Second, corner.Distances.Third));

    /// <summary>Writes a prepared corner cut and the oriented planes of its tool.</summary>
    public static VertexChamferCutRecord ToRecord(VertexChamferCut cut) =>
        new(cut.Vertex, cut.Edges, [.. cut.Points.Select(Write)], Write(cut.Plane), [.. cut.Tool.Select(Write)], cut.Volume, cut.Area);

    /// <summary>Writes the details of a refused corner.</summary>
    public static VertexChamferRefusalRecord ToRecord(VertexChamferRefusal refusal) => new((VertexChamferRefusalKindRecord)refusal.Kind,
        refusal.Vertex is { } vertex ? Write(vertex) : null, refusal.Pick is { } pick ? Write(pick) : null,
        refusal.OtherVertex is { } other ? Write(other) : null, refusal.EdgeCount, refusal.Distance, refusal.OtherDistance, refusal.EdgeLength);

    private static Point3d Read(Coordinate3 point) => new(point.X, point.Y, point.Z);
    private static Coordinate3 Write(Point3d point) => new(point.X, point.Y, point.Z);
    private static VertexChamferPlaneRecord Write(VertexChamferPlane plane) =>
        new(new Coordinate3(plane.Normal.X, plane.Normal.Y, plane.Normal.Z), plane.Offset);
}
