// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts query/face_surface.rs::face_surface_feet and its natural continuation of analytic surfaces.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Finds the closest perpendicular feet on the selected face's untrimmed support.</summary>
    /// <param name="face">The face whose support is used.</param>
    /// <param name="points">The finite positions in model coordinates.</param>
    /// <param name="modelTolerance">The nonnegative tangential distance allowed at an open side. Null uses the snapshot tolerance.</param>
    /// <returns>One entry per input position. A missing entry denotes an unsupported definition, a missing normal,
    /// or a closest point held at an open side beyond the allowed tangential distance.</returns>
    /// <remarks>An affine plane continues in its authored chart. A labeled cylinder, cone, sphere, or ring torus uses its
    /// analytic frame, with radians for angles and model units for axial distance. A spline uses the original natural UV domain.
    /// The closest spline point is selected before testing orthogonality. Procedural blends require a separate global search.</remarks>
    /// <exception cref="ArgumentException">A query position is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required foot or distance exceeds double precision.</exception>
    public BrepFaceSurfacePoint?[] GetFaceSurfaceFeet(BrepFaceId face, ReadOnlySpan<Point3d> points, double? modelTolerance = null)
    {
        var entity = RequireFaceForQuery(face);
        var tolerance = modelTolerance ?? Tolerance;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("The query positions must be finite.", nameof(points));
        var result = new BrepFaceSurfacePoint?[points.Length];
        if (points.IsEmpty || entity.ProceduralBlend is not null)
            return result;

        var form = entity.NurbsForm;
        var plane = entity.Plane;
        var analytic = plane is null ? ReadAnalyticFootSupport(entity) : null;
        for (var i = 0; i < points.Length; i++)
        {
            var point = points[i];
            if (plane is not null)
            {
                if (plane.TryDropPoint(point, out var foot))
                    result[i] = new(foot.Parameters, foot.Point, foot.Distance);
                continue;
            }
            if (analytic is { } support)
            {
                result[i] = ReadAnalyticFoot(support.Surface, support.Frame, point, tolerance);
                continue;
            }

            if (!form.TryDropPoint(point, out var closest))
                continue;
            var uv = closest.Parameters;
            const SplineKnotSide left = SplineKnotSide.Left;
            if (form.TryEvaluateNormal(uv.X, uv.Y, out var normal, left, left) &&
                point.OffsetFrom(closest.Point).Cross(normal).Length <= tolerance)
                result[i] = new(uv, closest.Point, closest.Distance);
        }
        return result;
    }

    private static (ISurface3d Surface, Frame3d Frame)? ReadAnalyticFootSupport(BrepFace face)
    {
        (ISurface3d? Surface, Frame3d Frame) support = face.SurfaceLabel switch
        {
            CylinderFaceLabel c => (new CylinderSurface3d(c.Frame, c.Radius), c.Frame),
            ConeFaceLabel c => (new ConeSurface3d(c.Frame, c.RadiusAtOrigin, c.HalfAngleRadians), c.Frame),
            SphereFaceLabel s => (new SphereSurface3d(s.Frame, s.Radius), s.Frame),
            TorusFaceLabel t when t.MajorRadius > t.MinorRadius =>
                (new TorusSurface3d(t.Frame, t.MajorRadius, t.MinorRadius, t.TubeStartRadians), t.Frame),
            _ => default,
        };
        return support.Surface is { } surface && face.NurbsForm.LiesOnAnalyticSupport(surface) ? (surface, support.Frame) : null;
    }

    private static BrepFaceSurfacePoint? ReadAnalyticFoot(ISurface3d support, Frame3d frame, Point3d point, double tolerance)
    {
        var local = frame.ToLocal(point);
        var radius = double.Hypot(local.X, local.Y);
        if (!local.IsFinite || !double.IsFinite(radius))
            throw new ArithmeticException("The point in the analytic frame exceeds double precision.");
        var u = PositiveTurn(Math.Atan2(local.Y, local.X));
        double v;
        Point3d position;
        switch (support)
        {
            case CylinderSurface3d:
                v = local.Z;
                position = support.Evaluate(u, v);
                break;
            case ConeSurface3d cone:
                var (sin, cos) = Math.SinCos(cone.HalfAngleRadians);
                v = cos * (sin * (radius - cone.RadiusAtOrigin) + cos * local.Z);
                if (Math.FusedMultiplyAdd(cone.Slope, v, cone.RadiusAtOrigin) > 0)
                {
                    position = cone.Evaluate(u, v);
                    break;
                }
                v = -cone.RadiusAtOrigin / cone.Slope;
                if (Math.Abs(Math.FusedMultiplyAdd(sin, radius, cos * (local.Z - v))) > tolerance)
                    return null;
                position = frame.ToWorld(new Point3d(0, 0, v));
                break;
            case SphereSurface3d:
                v = Math.Atan2(local.Z, radius);
                position = support.Evaluate(u, v);
                break;
            case TorusSurface3d torus:
                v = PositiveTurn(Math.Atan2(local.Z, radius - torus.MajorRadius) - torus.TubeStartRadians);
                position = torus.Evaluate(u, v);
                break;
            default:
                throw new InvalidOperationException("The face's analytic support does not define a continued foot.");
        }

        var distance = point.OffsetFrom(position).Length;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The analytic foot distance exceeds double precision.");
        return new(new(u, v), position, distance);

        static double PositiveTurn(double angle)
        {
            var wrapped = angle % Math.Tau;
            return wrapped < 0 ? wrapped + Math.Tau : wrapped;
        }
    }
}
