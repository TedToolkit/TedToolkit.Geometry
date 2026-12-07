// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/mesh_edit.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Point operations for portable mesh editing and placement.</summary>
public static class MeshEditOperations
{
    /// <summary>Applies the weighted displacement between the shape and its reference to a vertex.</summary>
    public static bool TryDeform(Coordinate3 point, Coordinate3 shape, Coordinate3 reference, double weight, out Coordinate3 result)
    {
        var success = MeshEditGeometry3d.TryDeform(Read(point), Read(shape), Read(reference), weight, out var moved);
        result = Write(moved);
        return success;
    }

    /// <summary>Gets the winding sense of the placement stored in a sixteen-coefficient row-vector matrix.</summary>
    public static bool TryReversesWinding(ReadOnlySpan<double> rowVectorMatrix, double determinantFloor, out bool reverses) =>
        MeshEditGeometry3d.TryReversesWinding(Transform3d.FromRowVectorMatrix(rowVectorMatrix), determinantFloor, out reverses);

    /// <summary>Applies the row-vector affine placement and then a unit scale to a portable vertex.</summary>
    public static bool TryPlace(ReadOnlySpan<double> rowVectorMatrix, Coordinate3 point, double unitScale, out Coordinate3 result)
    {
        var success = MeshEditGeometry3d.TryPlace(Transform3d.FromRowVectorMatrix(rowVectorMatrix), Read(point), unitScale, out var placed);
        result = Write(placed);
        return success;
    }

    /// <summary>Snaps a portable point's coordinate to zero within the inclusive tolerance.</summary>
    public static Coordinate3 SnapToPlane(Coordinate3 point, MeshCoordinateAxis axis, double tolerance) =>
        Write(MeshEditGeometry3d.SnapToPlane(Read(point), axis, tolerance));

    /// <summary>Interpolates the crossing of a portable segment and a selected coordinate plane.</summary>
    public static bool TryGetPlaneCrossing(Coordinate3 start, Coordinate3 end, MeshCoordinateAxis axis, out Coordinate3 result)
    {
        var success = MeshEditGeometry3d.TryGetPlaneCrossing(new(Read(start), Read(end)), axis, out var point);
        result = Write(point);
        return success;
    }

    /// <summary>Reflects a portable vertex and reports whether its reflected pair merges at the plane.</summary>
    public static (Coordinate3 Point, bool Merged) Mirror(Coordinate3 point, MeshCoordinateAxis axis, double seamLimit)
    {
        var (reflected, merged) = MeshEditGeometry3d.Mirror(Read(point), axis, seamLimit);
        return (Write(reflected), merged);
    }

    /// <summary>Converts a pair-merge distance to a local seam coordinate using the row-vector placement.</summary>
    public static bool TryGetMirrorSeamLimit(ReadOnlySpan<double> rowVectorMatrix, MeshCoordinateAxis axis, double tolerance,
        out double limit) =>
        MeshEditGeometry3d.TryGetMirrorSeamLimit(Transform3d.FromRowVectorMatrix(rowVectorMatrix), axis, tolerance, out limit);

    /// <summary>Converts an object-space snap tolerance using the output coordinate's plane normal.</summary>
    public static bool TryGetPlaneSnapLimit(ReadOnlySpan<double> rowVectorMatrix, MeshCoordinateAxis axis, double tolerance,
        out double limit) =>
        MeshEditGeometry3d.TryGetPlaneSnapLimit(Transform3d.FromRowVectorMatrix(rowVectorMatrix), axis, tolerance, out limit);
}
