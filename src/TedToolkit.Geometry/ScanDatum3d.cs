// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/scan_frame.rs.

namespace TedToolkit.Geometry;

/// <summary>An oriented datum plane with unsigned fit statistics.</summary>
/// <param name="Plane">The plane through the sample centroid, or the validated explicit plane.</param>
/// <param name="SampleCount">The number of samples, or zero for an explicit plane.</param>
/// <param name="RootMeanSquareDistance">The root mean square of the sample distances to the plane.</param>
/// <param name="MaximumDistance">The largest absolute sample distance to the plane.</param>
/// <param name="IsPlanar">Whether every sample is within the fitting tolerance.</param>
public readonly record struct ScanPlaneFit3d(Plane3d Plane, int SampleCount, double RootMeanSquareDistance,
    double MaximumDistance, bool IsPlanar);

/// <summary>The raw datum origin and its orthogonal projection onto the primary datum plane.</summary>
/// <param name="RawOrigin">The supplied origin.</param>
/// <param name="ProjectedOrigin">The point on the plane.</param>
/// <param name="Distance">The unsigned off-plane distance.</param>
public readonly record struct ScanOriginProjection3d(Point3d RawOrigin, Point3d ProjectedOrigin, double Distance);

/// <summary>The proper rigid map between two datum frames and its rotation diagnostics.</summary>
/// <param name="Transform">The map from the source frame to the target frame in world coordinates.</param>
/// <param name="Determinant">The determinant of the linear part, within 1e-6 of one.</param>
/// <param name="OrthogonalityError">The maximum absolute entry of the rotation Gram matrix minus the identity.</param>
public readonly record struct ScanRigidAlignment3d(Transform3d Transform, double Determinant, double OrthogonalityError);

/// <summary>Fits, projects, and aligns spatial scan datums.</summary>
public static class ScanDatum3d
{
    private const double MinimumDirectionLength = 1e-12;
    private const double MinimumSineToNormal = 1e-5;
    private const double RotationTolerance = 1e-6;

    /// <summary>Fits a least-squares plane and measures the distances from its samples.</summary>
    /// <param name="points">At least three finite, noncollinear points at the supplied tolerance.</param>
    /// <param name="tolerance">The finite positive model-space planarity tolerance.</param>
    /// <param name="fit">The plane and its residual statistics on success.</param>
    /// <returns>True for a finite plane, including a plane through scattered samples.</returns>
    public static bool TryFitPlane(ReadOnlySpan<Point3d> points, double tolerance, out ScanPlaneFit3d fit)
    {
        fit = default;
        if (points.Length < 3 || !(tolerance > 0 && double.IsFinite(tolerance)) ||
            !PointSetFitting.TryFitPlane(points, tolerance, out var fitDetails) || fitDetails.PlaneNormal is not { } normal)
            return false;
        var maximum = fitDetails.MaximumResidual;
        var squaredSum = 0d;
        if (maximum > 0)
            foreach (var point in points)
            {
                var scaled = point.OffsetFrom(fitDetails.Centroid).Dot(normal) / maximum;
                squaredSum += scaled * scaled;
            }
        var rms = maximum * Math.Sqrt(squaredSum / points.Length);
        fit = new(new(fitDetails.Centroid, normal), points.Length, rms, maximum, maximum <= tolerance);
        return true;
    }

    /// <summary>Normalizes a finite explicit plane and assigns zero residuals.</summary>
    /// <param name="plane">A plane origin and a nonzero normal.</param>
    /// <param name="fit">The normalized datum on success.</param>
    public static bool TryUsePlane(Plane3d plane, out ScanPlaneFit3d fit)
    {
        fit = default;
        if (!plane.Origin.IsFinite || !plane.Normal.TryUnitize(out var unitNormal))
            return false;
        fit = new(new(plane.Origin, unitNormal), 0, 0, 0, true);
        return true;
    }

    /// <summary>Projects an explicit direction onto a plane and normalizes the result.</summary>
    /// <param name="direction">A finite direction of length greater than 1e-12.</param>
    /// <param name="planeNormal">A finite nonzero plane normal.</param>
    /// <param name="projectedDirection">The in-plane unit direction on success.</param>
    /// <returns>True if the projection exceeds 1e-12 and the sine of the angle to the normal exceeds 1e-5.</returns>
    public static bool TryProjectDirection(Vector3d direction, Vector3d planeNormal, out Vector3d projectedDirection) =>
        TryProjectDirectionCore(direction, planeNormal, MinimumDirectionLength, out projectedDirection);

    /// <summary>Projects the direction from two measured points onto a plane and normalizes the result.</summary>
    /// <param name="from">The finite start point.</param>
    /// <param name="to">The finite end point.</param>
    /// <param name="planeNormal">A finite nonzero plane normal.</param>
    /// <param name="tolerance">A finite positive model-space threshold for both the source and projected lengths.</param>
    /// <param name="projectedDirection">The in-plane unit direction on success.</param>
    /// <returns>True if both lengths exceed the tolerance and the sine of the angle to the normal exceeds 1e-5.</returns>
    public static bool TryProjectDirection(Point3d from, Point3d to, Vector3d planeNormal, double tolerance,
        out Vector3d projectedDirection)
    {
        projectedDirection = default;
        return from.IsFinite && to.IsFinite && tolerance > 0 && double.IsFinite(tolerance) &&
            TryProjectDirectionCore(to.OffsetFrom(from), planeNormal, tolerance, out projectedDirection);
    }

    /// <summary>Projects an origin orthogonally onto a plane and reports the unsigned distance.</summary>
    /// <param name="plane">A finite plane origin and a nonzero normal.</param>
    /// <param name="rawOrigin">The finite origin to project.</param>
    /// <param name="projection">Both origins and the off-plane distance on success.</param>
    public static bool TryProjectOrigin(Plane3d plane, Point3d rawOrigin, out ScanOriginProjection3d projection)
    {
        projection = default;
        if (!plane.Origin.IsFinite || !rawOrigin.IsFinite || !plane.Normal.TryUnitize(out var unitNormal))
            return false;
        var distance = rawOrigin.OffsetFrom(plane.Origin).Dot(unitNormal);
        var projected = rawOrigin.Along(unitNormal, -distance);
        if (!projected.IsFinite || !double.IsFinite(distance))
            return false;
        projection = new(rawOrigin, projected, Math.Abs(distance));
        return true;
    }

    /// <summary>Builds a right-handed frame whose XY plane lies in the primary datum plane.</summary>
    /// <param name="plane">The finite primary plane and its nonzero normal.</param>
    /// <param name="direction">The proposed X direction to project into the plane.</param>
    /// <param name="rawOrigin">The point to project onto the plane as the frame origin.</param>
    /// <param name="frame">The orthonormal datum frame on success.</param>
    /// <param name="projection">The raw and projected origins on success.</param>
    /// <param name="flipNormal">Whether to reverse Z before deriving Y.</param>
    /// <param name="flipDirection">Whether to reverse X before deriving Y.</param>
    public static bool TryBuildFrame(Plane3d plane, Vector3d direction, Point3d rawOrigin, out Frame3d frame,
        out ScanOriginProjection3d projection, bool flipNormal = false, bool flipDirection = false)
    {
        frame = default;
        projection = default;
        if (!TryProjectOrigin(plane, rawOrigin, out var origin) ||
            !TryProjectDirection(direction, plane.Normal, out var x) || !plane.Normal.TryUnitize(out var z))
            return false;
        if (flipNormal)
            z = z.Scale(-1);
        if (flipDirection)
            x = x.Scale(-1);
        if (!x.Subtract(z.Scale(x.Dot(z))).TryUnitize(out x) || !z.Cross(x).TryUnitize(out var y) ||
            !Frame3d.TryReadOrthonormalAxes(origin.ProjectedOrigin, x, y, out frame))
            return false;
        projection = origin;
        return true;
    }

    /// <summary>Constructs the proper rigid transform that maps one datum frame to another.</summary>
    /// <param name="source">The source datum frame.</param>
    /// <param name="target">The target datum frame.</param>
    /// <param name="alignment">The transform and rotation diagnostics on success.</param>
    public static bool TryAlignFrames(Frame3d source, Frame3d target, out ScanRigidAlignment3d alignment)
    {
        alignment = default;
        if (!Transform3d.AreProperFrameAxes(source.XAxis, source.YAxis, source.ZAxis, RotationTolerance) ||
            !Transform3d.AreProperFrameAxes(target.XAxis, target.YAxis, target.ZAxis, RotationTolerance))
            return false;
        var map = Transform3d.FromFrame(Frame3d.CreateAlignment(source, target));
        if (!map.Origin.IsFinite || !Transform3d.AreProperFrameAxes(map.XAxis, map.YAxis, map.ZAxis, RotationTolerance))
            return false;
        var (x, y, z) = (map.XAxis, map.YAxis, map.ZAxis);
        var diagonalError = Math.Max(Math.Abs(x.LengthSquared - 1), Math.Max(Math.Abs(y.LengthSquared - 1), Math.Abs(z.LengthSquared - 1)));
        var crossError = Math.Max(Math.Abs(x.Dot(y)), Math.Max(Math.Abs(y.Dot(z)), Math.Abs(z.Dot(x))));
        var determinant = x.Cross(y).Dot(z);
        if (Math.Abs(determinant - 1) > RotationTolerance)
            return false;
        alignment = new(map, determinant, Math.Max(diagonalError, crossError));
        return true;
    }

    private static bool TryProjectDirectionCore(Vector3d direction, Vector3d planeNormal, double minimumLength,
        out Vector3d projectedDirection)
    {
        projectedDirection = default;
        if (!planeNormal.TryUnitize(out var unitNormal) || !direction.TryGetLengthAndDirection(out var length, out _) ||
            !(length > minimumLength && double.IsFinite(length)))
            return false;
        var projected = direction.Subtract(unitNormal.Scale(direction.Dot(unitNormal)));
        if (!projected.TryGetLengthAndDirection(out var projectedLength, out var unitProjected) ||
            !(projectedLength > minimumLength && double.IsFinite(projectedLength) && projectedLength / length > MinimumSineToNormal))
            return false;
        projectedDirection = unitProjected;
        return true;
    }
}
