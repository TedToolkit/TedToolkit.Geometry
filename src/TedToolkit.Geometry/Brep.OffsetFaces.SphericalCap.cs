// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar cap continuation on a sphere in solidcore-ops/src/offset/tests.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct SphericalPlanarCapMove(Frame3d Frame, double Radius, double Level,
        bool RetainsPositivePole, Point3d DiskOrigin, Vector3d Outward, RoundedInterval DiskProjection);

    private SphericalPlanarCapMove? ReadSphericalPlanarCapMove(BrepFaceId face, double tolerance)
    {
        if (ReadShellSphericalCap(tolerance) is not { } cap || face != cap.Disk)
            return null;

        var frame = cap.Frame;
        var radius = cap.Radius;
        var resolution = tolerance / 64;
        var dome = GetFace(cap.Dome);
        var definition = dome.SurfaceLabel;
        if (definition is SphereFaceLabel sphere)
        {
            if (sphere.Frame.Origin.OffsetFrom(frame.Origin).Length > resolution ||
                !(sphere.Radius > 0) || Math.Abs(sphere.Radius - radius) > resolution)
                return null;
            if (!dome.Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)))
                throw new NotSupportedException("The authored spherical support disagrees with the held face geometry.");

            // The rebuilt chart uses the authored frame. Test its pole and seam directions at
            // sphere scale so a small angular difference cannot relocate a large rim anchor.
            var angularResolution = Math.Min(1e-12, resolution / Math.Max(radius, sphere.Radius));
            if (sphere.Frame.ZAxis.Cross(frame.ZAxis).Length > angularResolution ||
                sphere.Frame.XAxis.Cross(frame.XAxis).Length > angularResolution || sphere.Frame.XAxis.Dot(frame.XAxis) <= 0)
                throw new NotSupportedException("The authored spherical frame cannot preserve the retained rim and seam.");
            frame = sphere.Frame;
            radius = sphere.Radius;
        }
        else if (definition is not null)
            return null;

        var diskFace = GetFace(face);
        if (ReadAxialCapPlane(diskFace, tolerance, allowCapRoundoff: true) is not { } disk ||
            ReadRoundPlane(face, frame.Origin, tolerance) is not { } plane ||
            plane.Normal.Cross(frame.ZAxis).Length > Math.Min(1e-12, resolution / radius) ||
            plane.Normal.Dot(cap.Frame.ZAxis) >= 0 || Math.Abs(plane.Level + cap.Level) > resolution)
            return null;
        return new(frame, radius, -plane.Level, frame.ZAxis.Dot(cap.Frame.ZAxis) > 0, disk.Origin, plane.Normal,
            SphericalDiskProjection(diskFace.Surface, disk.Origin, plane.Normal));
    }

    private static Brep MoveSphericalPlanarCap(SphericalPlanarCapMove cap, BrepFaceId face, double distance,
        double tolerance, double bodyZone)
    {
        var level = cap.Level - distance;
        if (!double.IsFinite(level) || level == cap.Level)
            throw new ArithmeticException("The spherical cap displacement cannot be resolved.");
        if (level <= -cap.Radius + tolerance)
        {
            var largest = cap.Radius + cap.Level;
            var message = FormattableString.Invariant(
                $"The displaced cap reaches the opposite pole. The distance to that pole is {largest:R}.");
            if (IsPastSphericalSide(cap, distance, bodyZone))
                throw new BrepOffsetPastSideException(message, face, distance, largest);
            throw new NotSupportedException(message);
        }
        if (level >= cap.Radius - tolerance)
            throw new InvalidOperationException("The displaced cap consumes the spherical cell.");

        // Distinct local levels can produce the same world placement before the controls are constructed.
        var axis = cap.Frame.ZAxis;
        var oldCenter = cap.Frame.Translate(axis.Scale(cap.RetainsPositivePole ? cap.Level : -cap.Level)).Origin;
        var movedCenter = cap.Frame.Translate(axis.Scale(cap.RetainsPositivePole ? level : -level)).Origin;
        if (!movedCenter.IsFinite || movedCenter == oldCenter)
            throw new ArithmeticException("The spherical cap displacement cannot be resolved in world coordinates.");

        var result = cap.RetainsPositivePole
            ? BrepPrimitives.CreateSphericalCapCell(cap.Frame, cap.Radius, level, tolerance)
            : BrepPrimitives.CreateSphericalLowerCapCell(cap.Frame, cap.Radius, -level, tolerance);

        // Both builders emit the dome followed by the disk. Its rounded controls can represent
        // the old plane even when the placement differs. Separate the actual control hulls along the
        // outward normal, which also covers any small disagreement between the two chart normals.
        var represented = SphericalDiskProjection(result.GetFace(new(1)).Surface, cap.DiskOrigin, cap.Outward);
        if (!represented.IsFinite || !cap.DiskProjection.IsFinite ||
            (distance > 0 ? represented.Low <= cap.DiskProjection.High : represented.High >= cap.DiskProjection.Low))
            throw new ArithmeticException("The spherical cap displacement cannot be resolved in world coordinates.");
        return result;
    }

    private static bool IsPastSphericalSide(SphericalPlanarCapMove cap, double distance, double bodyZone)
    {
        // SolidCore's past_extent requires the original plane to cut the sphere and the moved plane
        // to lie beyond its support, both by more than the body zone.
        var normal = new RoundedVector3d(cap.Outward);
        var normalLength = normal.Length();
        var center = new RoundedVector3d(cap.Frame.Origin);
        var oldHeight = (new RoundedVector3d(cap.DiskOrigin) - center).Dot(normal);
        var displacedOrigin = Transform3d.Identity.Translate(cap.Outward.Scale(distance)).Transform(cap.DiskOrigin);
        var newHeight = (new RoundedVector3d(displacedOrigin) - center).Dot(normal);
        // A world-coordinate rounding step alone must not put the requested displacement beyond the zone.
        var requestedHeight = oldHeight.TightAdd(normal.Dot(normal).TightMultiply(distance));
        var radius = (RoundedInterval)cap.Radius;
        var inner = radius.TightSubtract(bodyZone).TightMultiply(normalLength);
        var outer = radius.TightAdd(bodyZone).TightMultiply(normalLength);
        return inner.IsFinite && outer.IsFinite && oldHeight.IsFinite && newHeight.IsFinite && requestedHeight.IsFinite &&
            oldHeight.Low > -inner.Low && oldHeight.High < inner.Low &&
            Math.Min(newHeight.Low, requestedHeight.Low) > outer.High;
    }

    private static RoundedInterval SphericalDiskProjection(BSplineSurface disk, Point3d origin, Vector3d normal)
    {
        var anchor = new RoundedVector3d(origin);
        var outward = new RoundedVector3d(normal);
        var points = disk.ControlPoints;
        var range = Project(points[0]);
        foreach (var point in points[1..])
            range = range.Hull(Project(point));
        return range;

        RoundedInterval Project(Point3d point) => (new RoundedVector3d(point) - anchor).Dot(outward);
    }
}
