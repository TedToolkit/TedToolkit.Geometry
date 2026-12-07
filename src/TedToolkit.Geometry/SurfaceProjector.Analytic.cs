// Adapts SurfaceEval::project_with in SolidCore's eval/surface.rs and the plane projection in eval/uv.rs.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceProjector
{
    private bool TryProjectAnalytic(Point3d target, Point2d? hint, out SurfaceProjection projection)
    {
        projection = default;
        var uv = _surface is PlanarSurface3d plane ? ProjectPlane(plane, target) : ProjectCircular(target, hint?.X ?? 0);
        if (uv is not { } parameters || !IsFinite(parameters))
            return false;
        try
        {
            var point = _surface.Evaluate(parameters.X, parameters.Y);
            var distance = point.OffsetFrom(target).Length;
            if (!double.IsFinite(distance))
                return false;
            projection = new(parameters, point, distance);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static Point2d? ProjectPlane(PlanarSurface3d plane, Point3d target) =>
        ProjectPlaneDisplacement(plane, target.OffsetFrom(plane.Origin));

    internal static Point2d? ProjectPlaneDisplacement(PlanarSurface3d plane, Vector3d offset)
    {
        var uScale = plane.AxisU.MaximumMagnitude;
        var vScale = plane.AxisV.MaximumMagnitude;
        var u = plane.AxisU.Divide(uScale);
        var v = plane.AxisV.Divide(vScale);
        var normal = u.Cross(v);
        if (!normal.TryNormalizeDirection(out var unit))
            return null;

        var magnitude = normal.Length;
        return new(offset.Dot(v.Cross(unit)) / magnitude / uScale, offset.Dot(unit.Cross(u)) / magnitude / vScale);
    }

    private Point2d ProjectCircular(Point3d target, double angleHint)
    {
        var frame = _surface switch
        {
            CylinderSurface3d cylinder => cylinder.Frame,
            ConeSurface3d cone => cone.Frame,
            SphereSurface3d sphere => sphere.Frame,
            TorusSurface3d torus => torus.Frame,
            _ => throw new InvalidOperationException("The surface has no circular parameterization."),
        };
        var (angle, radius, height) = ReadRadialCoordinates(frame, target, angleHint);
        var meridian = _surface switch
        {
            ConeSurface3d cone => ProjectConeMeridian(radius, height, cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians)),
            SphereSurface3d => Math.Atan2(height, radius),
            TorusSurface3d torus => PeriodicParameterMath.PositiveRemainder(
                Math.Atan2(height, radius - torus.MajorRadius) - torus.TubeStartRadians, Math.Tau),
            _ => height,
        };
        return new(angle, meridian);
    }

    internal static (double Angle, double Radius, double Height) ReadRadialCoordinates(Frame3d frame, Point3d target, double angleHint)
    {
        var offset = target.OffsetFrom(frame.Origin);
        var x = offset.Dot(frame.XAxis);
        var y = offset.Dot(frame.YAxis);
        var angle = x == 0 && y == 0
            ? angleHint
            : PeriodicParameterMath.PositiveRemainder(Math.Atan2(y, x), Math.Tau);
        return (angle, double.Hypot(x, y), offset.Dot(frame.XAxis.Cross(frame.YAxis)));
    }

    internal static double ProjectConeMeridian(double radius, double height, double radiusAtOrigin, double slope) =>
        ((radius - radiusAtOrigin) * slope + height) / (1 + slope * slope);
}
