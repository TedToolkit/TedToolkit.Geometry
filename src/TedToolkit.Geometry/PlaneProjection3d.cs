// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the plane projection routines in SmGeomUtility.cpp and SmVector3d.h.

namespace TedToolkit.Geometry;

/// <summary>Parameters and operations for a geometric projection in three dimensions.</summary>
public readonly partial record struct PlaneProjection3d
{
    private PlaneProjection3d(ProjectionKind kind, Point3d origin, Vector3d axis, Vector3d auxiliary)
    {
        Kind = kind;
        Origin = origin;
        Axis = axis;
        Auxiliary = auxiliary;
    }

    internal enum ProjectionKind { Parallel, Perspective, Rotation, Oblique, StoredParallel }

    internal ProjectionKind Kind { get; }

    internal Point3d Origin { get; }

    internal Vector3d Axis { get; }

    internal Vector3d Auxiliary { get; }

    /// <summary>Creates a parallel projection using a point on the plane and its unit normal.</summary>
    public static PlaneProjection3d Parallel(Point3d origin, Vector3d unitNormal) =>
        new(ProjectionKind.Parallel, origin, unitNormal, default);

    internal static PlaneProjection3d StoredParallel(Point3d origin, Vector3d axis) =>
        new(ProjectionKind.StoredParallel, origin, axis, default);

    /// <summary>Creates a parallel projection along a direction that crosses the target plane.</summary>
    /// <param name="origin">A finite point on the target plane.</param>
    /// <param name="normal">The finite, nonzero plane normal.</param>
    /// <param name="direction">The finite, nonzero direction of the projecting lines.</param>
    public static PlaneProjection3d Parallel(Point3d origin, Vector3d normal, Vector3d direction) =>
        new(ProjectionKind.Oblique, origin, normal, direction);

    /// <summary>Creates a perspective projection using a point on the plane, its unit normal, and an eye position.</summary>
    public static PlaneProjection3d Perspective(Point3d origin, Vector3d unitNormal, Point3d eye) =>
        new(ProjectionKind.Perspective, origin, unitNormal, eye.OffsetFrom(default));

    /// <summary>Creates a projection onto the plane spanned by the rotation axis and an in-plane direction.</summary>
    /// <param name="axisOrigin">A finite point on the rotation axis.</param>
    /// <param name="unitAxis">The unit direction of the rotation axis.</param>
    /// <param name="inPlaneUnitDirection">The in-plane unit direction perpendicular to the rotation axis.</param>
    /// <remarks>The projection preserves the signed component along each plane direction.</remarks>
    public static PlaneProjection3d Rotation(Point3d axisOrigin, Vector3d unitAxis, Vector3d inPlaneUnitDirection) =>
        new(ProjectionKind.Rotation, axisOrigin, unitAxis, inPlaneUnitDirection);

    /// <summary>Projects a point, returning false when the projection is undefined or non-finite.</summary>
    /// <remarks>Parallel point projection accepts nonunit normals.</remarks>
    public bool TryProjectPoint(Point3d point, out Point3d projected)
    {
        projected = default;
        Point3d result;
        if (Kind == ProjectionKind.Oblique)
        {
            if (!TryGetParallelDirections(out var normal, out var direction, out var cosine))
                return false;
            result = point.Along(direction, Origin.OffsetFrom(point).Dot(normal) / cosine);
        }
        else
        {
            if (!HasProjectionAxes())
                return false;
            result = ProjectPointCore(point);
        }

        if (!result.IsFinite)
            return false;
        projected = result;
        return true;
    }

    /// <summary>Projects a displacement. In the perspective mode its base point determines the projected displacement.</summary>
    /// <remarks>The two-argument parallel projection requires a unit normal for this operation.</remarks>
    public bool TryProjectVector(Point3d basePoint, Vector3d displacement, out Vector3d projected)
    {
        projected = default;
        Vector3d result;
        if (Kind == ProjectionKind.Oblique)
        {
            if (!TryGetParallelDirections(out var normal, out var direction, out var cosine))
                return false;
            result = displacement.Subtract(direction.Scale(displacement.Dot(normal) / cosine));
        }
        else
        {
            if (!HasProjectionAxes())
                return false;
            result = ProjectVectorCore(basePoint, displacement);
        }

        if (!result.IsFinite)
            return false;
        projected = result;
        return true;
    }

    /// <summary>Returns the absolute normal component of the offset to a parallel or perspective projection plane.</summary>
    /// <remarks>The native distance formula assumes a unit normal and accepts normals shorter than unit length.</remarks>
    public bool TryGetPlaneDistance(Point3d point, out double distance)
    {
        distance = 0;
        if (Kind is ProjectionKind.Rotation or ProjectionKind.StoredParallel || Axis.LengthSquared - 1 > Line3d.EffectiveZero)
            return false;
        var offset = Math.Abs(point.OffsetFrom(Origin).Dot(Axis));
        if (!double.IsFinite(offset))
            return false;
        distance = offset;
        return true;
    }

    internal static Point3d ProjectParallelPoint(Point3d point, Point3d origin, Vector3d normal) =>
        point.Along(normal, -point.OffsetFrom(origin).Dot(normal) / normal.LengthSquared);

    internal Point3d ProjectPointCore(Point3d point)
    {
        if (Kind == ProjectionKind.Parallel)
            return ProjectParallelPoint(point, Origin, Axis);
        if (Kind == ProjectionKind.StoredParallel)
            return point.Along(Axis, -point.OffsetFrom(Origin).Dot(Axis));
        if (Kind == ProjectionKind.Perspective)
            return Auxiliary.Add(PerspectiveOffset(point)).AsPoint();

        var offset = point.OffsetFrom(Origin);
        return Origin.Along(Axis, offset.Dot(Axis)).Along(Auxiliary, offset.Dot(Auxiliary));
    }

    internal Vector3d ProjectVectorCore(Point3d basePoint, Vector3d displacement) => Kind switch
    {
        ProjectionKind.Parallel or ProjectionKind.StoredParallel => displacement.Subtract(Axis.Scale(displacement.Dot(Axis))),
        ProjectionKind.Perspective => PerspectiveOffset(basePoint.Along(displacement, 1)).Subtract(PerspectiveOffset(basePoint)),
        _ => Axis.Scale(displacement.Dot(Axis)).Add(Auxiliary.Scale(displacement.Dot(Auxiliary))),
    };

    internal Vector3d PerspectiveOffset(Point3d point)
    {
        var eye = Auxiliary.AsPoint();
        var offset = point.OffsetFrom(eye);
        return offset.Scale(Origin.OffsetFrom(eye).Dot(Axis) / offset.Dot(Axis));
    }

    internal bool TryGetParallelDirections(out Vector3d normal, out Vector3d direction, out double cosine)
    {
        normal = direction = default;
        cosine = 0;
        if (!Origin.IsFinite || !Axis.TryNormalizeDirection(out normal))
            return false;
        if (Kind == ProjectionKind.Parallel)
        {
            direction = normal;
            cosine = normal.Dot(normal);
            return true;
        }
        if (Kind != ProjectionKind.Oblique || !Auxiliary.TryNormalizeDirection(out direction))
            return false;
        cosine = normal.Dot(direction);
        return Math.Abs(cosine) >= 1e-9;
    }

    private bool HasProjectionAxes() =>
        Origin.IsFinite && (Kind == ProjectionKind.StoredParallel
            ? Axis.IsFinite
            : Axis.LengthSquared > 0 && double.IsFinite(Axis.LengthSquared) &&
              (Kind != ProjectionKind.Rotation || Auxiliary.LengthSquared > 0 && double.IsFinite(Auxiliary.LengthSquared)));
}
