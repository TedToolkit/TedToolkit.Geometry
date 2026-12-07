// Adapts coaxial, meridian, meridians_cross and BlendQuadric::foot in SolidCore's blend/fillet_exact.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct RevolvedSupport(BlendSupportKind Kind, Point3d Origin, Vector3d Axis, double Radius,
        double Additional = 0)
    {
        public bool HasAxis => Kind is BlendSupportKind.Cylinder or BlendSupportKind.Cone or BlendSupportKind.Torus;

        public Meridian MeridianAbout(Line3d axis)
        {
            var height = Origin.OffsetFrom(axis.Origin).Dot(axis.Direction);
            var aligned = Axis.Dot(axis.Direction) < 0 ? -1 : 1;
            return Kind switch
            {
                BlendSupportKind.Plane => new(new(0, height, 0), new(0, aligned, 0), 0),
                BlendSupportKind.Cylinder => new(new(Radius, 0, 0), new(1, 0, 0), 0),
                BlendSupportKind.Cone => new(new(Radius, height, 0), new(Math.Cos(Additional), -aligned * Math.Sin(Additional), 0), 0),
                BlendSupportKind.Sphere => new(new(0, height, 0), default, Radius),
                BlendSupportKind.Torus => new(new(Radius, height, 0), default, Additional),
                _ => throw new InvalidOperationException("The support has no analytic meridian."),
            };
        }
    }

    // The meridian coordinates are stored in XY to reuse the curve intersection routines.
    private readonly record struct Meridian(Point3d Origin, Vector3d Normal, double Radius)
    {
        public bool IsCircle => Radius > 0;
        public Vector3d Tangent => new(-Normal.Y, Normal.X, 0);
        public Circle3d Circle => new(Frame3d.Identity.Translate(Origin.OffsetFrom(default)), Radius);

        public bool TryOffset(double distance, double tolerance, out Meridian offset)
        {
            offset = IsCircle ? this with { Radius = Radius + distance } : this with { Origin = Origin.Along(Normal, distance) };
            return offset.Origin.IsFinite && (!IsCircle || offset.Radius > tolerance && double.IsFinite(offset.Radius));
        }

        public bool TryFoot(Point3d center, double offset, double tolerance, out Point3d foot)
        {
            foot = default;
            var delta = center.OffsetFrom(Origin);
            if (!IsCircle)
            {
                var distance = delta.Dot(Normal);
                foot = center.Along(Normal, -distance);
                return foot.IsFinite && foot.X > tolerance && Math.Abs(distance - offset) <= tolerance;
            }
            if (!delta.TryNormalizeDirection(out var radial))
                return false;
            foot = Origin.Along(radial, Radius);
            return foot.IsFinite && foot.X > tolerance && Math.Abs(delta.Length - Radius - offset) <= tolerance;
        }
    }

    private static bool TryReadRevolvedSupport(ISurface3d surface, out RevolvedSupport value)
    {
        value = surface switch
        {
            PlanarSurface3d plane when TryReadPlaneNormal(plane, out var normal) => new(BlendSupportKind.Plane, plane.Origin, normal, 0),
            CylinderSurface3d cylinder => new(BlendSupportKind.Cylinder, cylinder.Frame.Origin, cylinder.Frame.ZAxis, cylinder.Radius),
            ConeSurface3d cone => new(BlendSupportKind.Cone, cone.Frame.Origin, cone.Frame.ZAxis, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereSurface3d sphere => new(BlendSupportKind.Sphere, sphere.Frame.Origin, default, sphere.Radius),
            TorusSurface3d torus => new(BlendSupportKind.Torus, torus.Frame.Origin, torus.Frame.ZAxis, torus.MajorRadius, torus.MinorRadius),
            _ => default,
        };
        return value.Kind != BlendSupportKind.Free;
    }

    private static bool TryReadCommonAxis(RevolvedSupport first, RevolvedSupport second, double tolerance, out Line3d axis)
    {
        axis = default;
        if (first.HasAxis || second.HasAxis)
        {
            var directed = first.HasAxis ? first : second;
            var other = first.HasAxis ? second : first;
            if ((other.HasAxis || other.Kind == BlendSupportKind.Plane) &&
                directed.Axis.Cross(other.Axis).Length > AngularRoundoff)
                return false;
            if (other.Kind != BlendSupportKind.Plane)
            {
                var offset = other.Origin.OffsetFrom(directed.Origin);
                if (!(offset.Subtract(directed.Axis.Scale(offset.Dot(directed.Axis))).Length <= tolerance))
                    return false;
            }
            axis = new(directed.Origin, directed.Axis);
            return true;
        }
        if (first.Kind == BlendSupportKind.Sphere && second.Kind == BlendSupportKind.Sphere)
        {
            var offset = second.Origin.OffsetFrom(first.Origin);
            if (!(offset.Length > tolerance) || !offset.TryNormalizeDirection(out var direction))
                return false;
            axis = new(first.Origin, direction);
            return true;
        }
        if (first.Kind == second.Kind)
            return false;
        var sphere = first.Kind == BlendSupportKind.Sphere ? first : second;
        var plane = first.Kind == BlendSupportKind.Plane ? first : second;
        axis = new(sphere.Origin, plane.Axis);
        return true;
    }

    private static bool TryReadCircularStation(Meridian a, Meridian b, Point3d hint, double tolerance, out Point3d station)
    {
        station = default;
        if (!hint.IsFinite)
            return false;
        Span<Point3d> points = stackalloc Point3d[2];
        int count;
        if (!a.IsCircle && !b.IsCircle)
        {
            var den = a.Tangent.Cross(b.Tangent).Z;
            if (den == 0)
                return false;
            points[0] = a.Origin.Along(a.Tangent, b.Origin.OffsetFrom(a.Origin).Cross(b.Tangent).Z / den);
            count = 1;
        }
        else if (a.IsCircle && b.IsCircle)
        {
            if (!a.Circle.TryIntersectProjectedCircle(b.Circle, points, out count, out _))
                return false;
        }
        else
        {
            var line = a.IsCircle ? b : a;
            var circle = a.IsCircle ? a : b;
            Span<double> parameters = stackalloc double[2];
            if (!circle.Circle.TryIntersectProjectedLine(new(line.Origin, line.Tangent), parameters, out count))
                return false;
            for (var i = 0; i < count; i++)
                points[i] = line.Origin.Along(line.Tangent, parameters[i]);
        }

        var best = double.PositiveInfinity;
        foreach (var point in points[..count])
        {
            var distance = point.OffsetFrom(hint).Length;
            if (point.IsFinite && point.X > tolerance && distance < best)
                (station, best) = (point, distance);
        }
        return double.IsFinite(best);
    }
}
