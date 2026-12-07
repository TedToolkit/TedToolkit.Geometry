// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/datum/surface.rs.

namespace TedToolkit.Geometry;

/// <summary>A point on a support and the natural unit normal there.</summary>
public readonly record struct SurfaceDatum(Point3d Point, Vector3d Normal);

/// <summary>Reads axes, centers, and normal datums of untrimmed analytic supports.</summary>
public static class DatumSurfaceQueries
{
    /// <summary>Validates a definition and normalizes each of its directions.</summary>
    /// <exception cref="ArgumentException">A coordinate or dimension is invalid.</exception>
    /// <exception cref="DatumConstructionException">A required direction has zero length.</exception>
    public static AnalyticSurfaceDefinition Normalize(AnalyticSurfaceDefinition surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return surface switch
        {
            AnalyticSurfaceDefinition.Plane p => p with { Point = CheckPoint(p.Point), Normal = Unit(p.Normal) },
            AnalyticSurfaceDefinition.Cylinder c => c with
            {
                Origin = CheckPoint(c.Origin), Radius = Radius(c.Radius), Axis = Unit(c.Axis),
            },
            AnalyticSurfaceDefinition.Sphere s => s with { Center = CheckPoint(s.Center), Radius = Radius(s.Radius) },
            AnalyticSurfaceDefinition.Cone c => c with
            {
                Apex = CheckPoint(c.Apex), HalfAngleRadians = ConeAngle(c.HalfAngleRadians), Axis = Unit(c.Axis),
            },
            AnalyticSurfaceDefinition.Torus t => t with
            {
                Center = CheckPoint(t.Center), MajorRadius = Radius(t.MajorRadius), MinorRadius = Radius(t.MinorRadius), Axis = Unit(t.Axis),
            },
            _ => throw Error(DatumFailure.NotAnalytic, "A supported analytic definition is required."),
        };
    }

    /// <summary>Gets the unit axis of a cylinder, cone, or torus. The cone axis starts at its apex.</summary>
    /// <exception cref="DatumConstructionException">The surface does not supply an axis.</exception>
    public static Line3d GetAxis(AnalyticSurfaceDefinition surface) => Normalize(surface) switch
    {
        AnalyticSurfaceDefinition.Cylinder c => new(c.Origin, c.Axis),
        AnalyticSurfaceDefinition.Cone c => new(c.Apex, c.Axis),
        AnalyticSurfaceDefinition.Torus t => new(t.Center, t.Axis),
        _ => throw Error(DatumFailure.NoAxis, "The surface does not supply an axis."),
    };

    /// <summary>Gets the center of a sphere or torus.</summary>
    /// <exception cref="DatumConstructionException">The surface does not supply a center.</exception>
    public static Point3d GetCenter(AnalyticSurfaceDefinition surface) => Normalize(surface) switch
    {
        AnalyticSurfaceDefinition.Sphere s => s.Center,
        AnalyticSurfaceDefinition.Torus t => t.Center,
        _ => throw Error(DatumFailure.NoCenter, "The surface does not supply a center."),
    };

    /// <summary>Gets the nearest point on the analytic support and its natural unit normal.</summary>
    /// <exception cref="ArgumentException">A coordinate, radius, or half-angle is invalid.</exception>
    /// <exception cref="DatumConstructionException">The foot or its normal is ambiguous near the axis, center, or apex.</exception>
    public static SurfaceDatum GetFootAndNormal(AnalyticSurfaceDefinition surface, Point3d point, DatumTolerances? tolerances = null)
    {
        var tol = (tolerances ?? DatumTolerances.Default).Linear;
        CheckPoint(point);
        var result = Normalize(surface) switch
        {
            AnalyticSurfaceDefinition.Plane p => new SurfaceDatum(
                point.Along(p.Normal, -point.GetSignedProjection(p.Point, p.Normal)), p.Normal),
            AnalyticSurfaceDefinition.Cylinder c => ProjectCylinder(c, point, tol),
            AnalyticSurfaceDefinition.Cone c => ProjectCone(c, point, tol),
            AnalyticSurfaceDefinition.Sphere s => OnRing(s.Center, point.OffsetFrom(s.Center), s.Radius, tol),
            AnalyticSurfaceDefinition.Torus t => ProjectTorus(t, point, tol),
            _ => throw Error(DatumFailure.NotAnalytic, "A supported analytic definition is required."),
        };
        CheckResult(result.Point);
        return result;
    }

    /// <summary>Selects the point whose radial normal faces the rotated reference on the side of the witness point.</summary>
    /// <param name="surface">The analytic support.</param>
    /// <param name="at">The point choosing the side and, for cylinders and cones, the axial station.</param>
    /// <param name="towards">The nonzero reference direction for curved supports.</param>
    /// <param name="angleRadians">The right-hand turn about the surface axis. Spheres accept zero only.</param>
    /// <param name="tolerances">Optional model tolerances for the radial reference and apex checks.</param>
    /// <returns>The selected point. Planes return the supplied witness, and tori use the outer equator.</returns>
    /// <exception cref="DatumConstructionException">The reference, station, or surface does not determine the requested point.</exception>
    public static Point3d GetFacingPoint(AnalyticSurfaceDefinition surface, Point3d at, Vector3d towards,
        double angleRadians, DatumTolerances? tolerances = null)
    {
        CheckPoint(at);
        if (!towards.IsFinite || !double.IsFinite(angleRadians))
            throw new ArgumentException("The facing reference and angle must be finite.");
        var tol = tolerances ?? DatumTolerances.Default;
        var point = Normalize(surface) switch
        {
            AnalyticSurfaceDefinition.Plane => at,
            AnalyticSurfaceDefinition.Cylinder c => c.Origin.Along(c.Axis, at.GetSignedProjection(c.Origin, c.Axis))
                .Along(Around(c.Axis, c.Origin, at, towards, angleRadians, tol), c.Radius),
            AnalyticSurfaceDefinition.Cone c => FaceCone(c, at, towards, angleRadians, tol),
            AnalyticSurfaceDefinition.Sphere s => FaceSphere(s, at, towards, angleRadians),
            AnalyticSurfaceDefinition.Torus t => t.Center.Along(Around(t.Axis, t.Center, at, towards, angleRadians, tol),
                t.MajorRadius + t.MinorRadius),
            _ => throw Error(DatumFailure.NotAnalytic, "A supported analytic definition is required."),
        };
        return CheckResult(point);
    }

    private static SurfaceDatum ProjectCylinder(AnalyticSurfaceDefinition.Cylinder cylinder, Point3d point, double tolerance)
    {
        var displacement = point.OffsetFrom(cylinder.Origin);
        var height = displacement.Dot(cylinder.Axis);
        return OnRing(cylinder.Origin.Along(cylinder.Axis, height),
            displacement.Subtract(cylinder.Axis.Scale(height)), cylinder.Radius, tolerance);
    }

    private static SurfaceDatum ProjectCone(AnalyticSurfaceDefinition.Cone cone, Point3d point, double tolerance)
    {
        var displacement = point.OffsetFrom(cone.Apex);
        var radial = OffAxis(Rejection(displacement, cone.Axis), tolerance);
        var (sin, cos) = Math.SinCos(cone.HalfAngleRadians);
        var generator = cone.Axis.Scale(cos).Add(radial.Scale(sin));
        var along = displacement.Dot(generator);
        if (along <= tolerance)
            throw Error(DatumFailure.BehindApex, "The closest point lies at the apex, where there is no single normal.");
        return new(cone.Apex.Along(generator, along), radial.Scale(cos).Subtract(cone.Axis.Scale(sin)));
    }

    private static SurfaceDatum ProjectTorus(AnalyticSurfaceDefinition.Torus torus, Point3d point, double tolerance)
    {
        var radial = OffAxis(Rejection(point.OffsetFrom(torus.Center), torus.Axis), tolerance);
        var tube = torus.Center.Along(radial, torus.MajorRadius);
        return OnRing(tube, point.OffsetFrom(tube), torus.MinorRadius, tolerance);
    }

    private static SurfaceDatum OnRing(Point3d center, Vector3d direction, double radius, double tolerance)
    {
        var radial = OffAxis(direction, tolerance);
        return new(center.Along(radial, radius), radial);
    }

    private static Point3d FaceCone(AnalyticSurfaceDefinition.Cone cone, Point3d at, Vector3d towards, double angle, DatumTolerances tol)
    {
        var direction = Around(cone.Axis, cone.Apex, at, towards, angle, tol);
        var height = at.GetSignedProjection(cone.Apex, cone.Axis);
        if (height <= tol.Linear)
            throw Error(DatumFailure.BehindApex, "The facing station must be above the cone's apex.");
        return cone.Apex.Along(cone.Axis, height).Along(direction, height * Math.Tan(cone.HalfAngleRadians));
    }

    private static Point3d FaceSphere(AnalyticSurfaceDefinition.Sphere sphere, Point3d at, Vector3d towards, double angle)
    {
        if (angle != 0)
            throw Error(DatumFailure.NoAxis, "A sphere does not supply an axis for a nonzero turn.");
        return sphere.Center.Along(OnSameSide(Unit(towards), at.OffsetFrom(sphere.Center)), sphere.Radius);
    }

    private static Vector3d Around(Vector3d axis, Point3d anchor, Point3d at, Vector3d towards, double angle, DatumTolerances tol)
    {
        var reference = Unit(towards);
        if (tol.IsTiltWithin(reference.Cross(axis).Length, tol.GetExtent([at, anchor])))
            throw Error(DatumFailure.ReferenceAlongAxis, "The facing reference follows the support's axis within tolerance.");
        var radial = Unit(Rejection(reference, axis));
        var (sin, cos) = Math.SinCos(angle);
        var turned = radial.Scale(cos).Add(axis.Cross(radial).Scale(sin));
        return OnSameSide(turned, Rejection(at.OffsetFrom(anchor), axis));
    }

    private static Vector3d Rejection(Vector3d direction, Vector3d axis) => direction.Subtract(axis.Scale(direction.Dot(axis)));

    private static Vector3d OnSameSide(Vector3d direction, Vector3d side) => direction.Dot(side) < 0 ? direction.Scale(-1) : direction;

    private static Vector3d OffAxis(Vector3d radial, double tolerance)
    {
        if (radial.Length <= tolerance)
            throw Error(DatumFailure.PointOnAxis, "The closest point has no unique radial direction.");
        return Unit(radial);
    }

    private static Vector3d Unit(Vector3d direction)
    {
        if (!direction.IsFinite)
            throw new ArgumentException("The support direction must be finite.");
        return direction.TryNormalizeDirection(out var unit)
            ? unit : throw Error(DatumFailure.NoDirection, "The support direction must be nonzero.");
    }

    private static Point3d CheckPoint(Point3d point) => point.IsFinite
        ? point : throw new ArgumentException("The support point must be finite.");

    private static Point3d CheckResult(Point3d point) => point.IsFinite
        ? point : throw new ArithmeticException("The surface datum is outside the finite range.");

    private static double Radius(double radius) => radius > 0 && double.IsFinite(radius)
        ? radius : throw new ArgumentException("The support radius must be finite and positive.");

    private static double ConeAngle(double angle) => angle > 0 && angle < Math.PI / 2
        ? angle : throw new ArgumentException("The cone's half-angle must be between zero and pi/2.");

    private static DatumConstructionException Error(DatumFailure reason, string message) => new(reason, message);
}
