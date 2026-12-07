// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/mesh_edit.rs.

namespace TedToolkit.Geometry;

/// <summary>The coordinate normal of a plane through the origin.</summary>
public enum MeshCoordinateAxis
{
    /// <summary>The X coordinate and the YZ plane.</summary>
    X,
    /// <summary>The Y coordinate and the XZ plane.</summary>
    Y,
    /// <summary>The Z coordinate and the XY plane.</summary>
    Z,
}

/// <summary>Point operations for polygonal mesh editing and placement.</summary>
public static class MeshEditGeometry3d
{
    /// <summary>Applies the weighted difference between a shape and its reference to a mesh vertex.</summary>
    /// <returns>Whether the resulting vertex is finite.</returns>
    public static bool TryDeform(Point3d point, Point3d shape, Point3d reference, double weight, out Point3d result) =>
        TryGetFinite(point.Along(shape.OffsetFrom(reference), weight), out result);

    /// <summary>Determines whether a placement reverses winding at the specified absolute determinant floor.</summary>
    /// <returns>Whether the linear part has a finite determinant whose magnitude reaches the floor.</returns>
    public static bool TryReversesWinding(Transform3d placement, double determinantFloor, out bool reverses)
    {
        reverses = false;
        var determinant = placement.XAxis.Dot(placement.YAxis.Cross(placement.ZAxis));
        if (!double.IsFinite(determinant) || !(Math.Abs(determinant) >= determinantFloor))
            return false;
        reverses = determinant < 0;
        return true;
    }

    /// <summary>Applies an affine mesh placement, then converts the resulting coordinates by a unit scale.</summary>
    /// <returns>Whether the scaled vertex is finite.</returns>
    public static bool TryPlace(Transform3d placement, Point3d point, double unitScale, out Point3d result) =>
        TryGetFinite(placement.Transform(point).OffsetFrom(default).Scale(unitScale).AsPoint(), out result);

    /// <summary>Snaps a vertex to the coordinate plane when its absolute coordinate is within the inclusive tolerance.</summary>
    public static Point3d SnapToPlane(Point3d point, MeshCoordinateAxis axis, double tolerance) =>
        Math.Abs(Read(point, axis)) <= tolerance ? Replace(point, axis, 0) : point;

    /// <summary>Interpolates a segment crossing a coordinate plane and sets its plane coordinate to zero.</summary>
    /// <remarks>The caller selects a crossing segment. The interpolation fraction is clamped to its endpoints.</remarks>
    public static bool TryGetPlaneCrossing(LineSegment3d segment, MeshCoordinateAxis axis, out Point3d result)
    {
        result = default;
        if (axis is < MeshCoordinateAxis.X or > MeshCoordinateAxis.Z)
            return false;
        var start = Read(segment.Start, axis);
        var end = Read(segment.End, axis);
        var fraction = Math.Clamp(start / (start - end), 0, 1);
        return TryGetFinite(Replace(segment.Start.Along(segment.End.OffsetFrom(segment.Start), fraction), axis, 0), out result);
    }

    /// <summary>Reflects a vertex, merging it onto the plane when its absolute coordinate is below the seam limit.</summary>
    public static (Point3d Point, bool Merged) Mirror(Point3d point, MeshCoordinateAxis axis, double seamLimit)
    {
        if (axis is < MeshCoordinateAxis.X or > MeshCoordinateAxis.Z)
            return (point, false);
        var coordinate = Read(point, axis);
        var merged = Math.Abs(coordinate) < seamLimit;
        return (Replace(point, axis, merged ? 0 : -coordinate), merged);
    }

    /// <summary>Converts a model-space mirror pair tolerance to a local seam coordinate.</summary>
    /// <remarks>The pair separation accounts for the length of the placed local axis in both directions from the plane.</remarks>
    public static bool TryGetMirrorSeamLimit(Transform3d placement, MeshCoordinateAxis axis, double tolerance, out double limit)
    {
        limit = default;
        var direction = axis switch
        {
            MeshCoordinateAxis.X => placement.XAxis,
            MeshCoordinateAxis.Y => placement.YAxis,
            MeshCoordinateAxis.Z => placement.ZAxis,
            _ => default,
        };
        var length = Math.Sqrt(direction.LengthSquared);
        if (!(length > 0 && double.IsFinite(length)))
            return false;
        limit = tolerance / (2 * length);
        return true;
    }

    /// <summary>Converts a model-space snap tolerance into a coordinate-plane threshold.</summary>
    /// <param name="modelToPlane">The affine map taking object coordinates into the plane's coordinate frame.</param>
    /// <param name="axis">The output coordinate representing the plane equation.</param>
    /// <param name="tolerance">The finite nonnegative Euclidean distance in object units.</param>
    /// <param name="limit">The finite threshold for the output coordinate.</param>
    public static bool TryGetPlaneSnapLimit(Transform3d modelToPlane, MeshCoordinateAxis axis, double tolerance, out double limit)
    {
        limit = default;
        if (axis is < MeshCoordinateAxis.X or > MeshCoordinateAxis.Z || !(tolerance >= 0 && double.IsFinite(tolerance)))
            return false;
        var normal = new Vector3d(Read(modelToPlane.XAxis.AsPoint(), axis), Read(modelToPlane.YAxis.AsPoint(), axis),
            Read(modelToPlane.ZAxis.AsPoint(), axis));
        var length = Math.Sqrt(normal.LengthSquared);
        var scaled = tolerance * length;
        if (!(length > 0 && double.IsFinite(scaled)))
            return false;
        limit = scaled;
        return true;
    }

    private static bool TryGetFinite(Point3d point, out Point3d result)
    {
        result = default;
        if (!point.IsFinite)
            return false;
        result = point;
        return true;
    }

    private static double Read(Point3d point, MeshCoordinateAxis axis) => axis switch
    {
        MeshCoordinateAxis.X => point.X,
        MeshCoordinateAxis.Y => point.Y,
        MeshCoordinateAxis.Z => point.Z,
        _ => double.NaN,
    };

    private static Point3d Replace(Point3d point, MeshCoordinateAxis axis, double value) => axis switch
    {
        MeshCoordinateAxis.X => point with { X = value },
        MeshCoordinateAxis.Y => point with { Y = value },
        MeshCoordinateAxis.Z => point with { Z = value },
        _ => point,
    };
}
