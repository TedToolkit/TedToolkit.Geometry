// Adapts spline_circle, canonical, flat_cone, and offset in solidcore-step/src/topology/swept.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static (ISurface3d Surface, bool Reverses) FlattenCone(ConeSurface3d cone, StepFaceBounds bounds,
        StepFaceTopology topology, double tolerance)
    {
        // Height varies linearly with signed radius. The apex bounds the inward deviation.
        var radius = cone.RadiusAtOrigin;
        var angle = cone.HalfAngleRadians;
        var cotangent = Math.Cos(angle) / Math.Sin(angle);
        if (!(Math.Abs(radius * cotangent) <= tolerance))
            return (cone, false);
        var frame = cone.Frame;
        var widest = -1d;
        var height = 0d;
        foreach (var point in SweepBoundaryPoints(bounds, topology))
        {
            var local = frame.ToLocal(point);
            if (!(Math.Abs(local.Z) <= tolerance))
                return (cone, false);
            var radial = double.Hypot(local.X, local.Y);
            if (radial <= widest)
                continue;
            widest = radial;
            height = local.Z;
        }
        if (widest < 0)
            return (cone, false);

        // STEP's normal has axial component -rho * tan(angle), where rho is the signed radius.
        var tangent = Math.Tan(angle);
        var reverses = (radius + height * tangent) * tangent > 0;
        return (new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis), reverses);
    }

    private static (ISurface3d Surface, bool Reverses) CanonicalFaceSupport(ulong id, ISurface3d surface,
        StepFaceBounds bounds, StepFaceTopology topology, double tolerance)
    {
        switch (surface)
        {
            case StepRectangularTrimmedSurface trimmed:
                return CanonicalFaceSupport(id, trimmed.Basis, bounds, topology, tolerance);
            case StepOffsetSurface offset:
            {
                var (basis, reverses) = CanonicalFaceSupport(id, offset.Basis, bounds, topology, tolerance);
                return (OffsetAnalyticSupport(id, basis, reverses ? -offset.Distance : offset.Distance), reverses);
            }
            case ConeSurface3d cone:
                return FlattenCone(cone, bounds, topology, tolerance);
            case LinearExtrusionSurface3d extrusion when
                TryReadCircularProfile(extrusion.Profile, out var circle, out var extrusionProfileFlips) &&
                extrusion.TranslationPerUnit.TryNormalizeDirection(out var axis) &&
                axis.Cross(circle.Frame.ZAxis).Length <= 1e-12:
                return (new CylinderSurface3d(circle.Frame, circle.Radius), (axis.Dot(circle.Frame.ZAxis) < 0) ^ extrusionProfileFlips);
            case PlacedRevolutionSurface3d { ProfileParameterFirst: false } revolution when
                revolution.Placement == Transform3d.Identity && TryReadCircularProfile(revolution.Profile, out var circle, out var revolutionProfileFlips) &&
                TryCanonicalTorus(revolution, circle, out var torus, out var reverses):
                return (torus!, reverses ^ revolutionProfileFlips);
            default:
                return (surface, false);
        }
    }

    private static bool TryReadCircularProfile(ICurve3d source, out Circle3d circle, out bool reverses)
    {
        reverses = false;
        source = SpatialBasis(source);
        while (source is StepTrimmedCurve trimmed)
        {
            reverses ^= !trimmed.SenseAgreement;
            source = SpatialBasis(trimmed.Basis);
        }
        switch (source)
        {
            case Circle3d { Radius: > 0 } analytic:
                circle = analytic;
                return true;
            case BSplineCurve spline:
                return TryReadSplineCircle(spline, out circle);
            default:
                circle = default;
                return false;
        }
    }

    internal static bool TryReadSplineCircle(BSplineCurve spline, out Circle3d circle) =>
        TryReadSplineCircle(spline, out circle, out _);

    private static bool TryReadSplineCircle(BSplineCurve spline, out Circle3d circle, out double sweptAngle)
    {
        const int samples = 64;
        circle = default;
        sweptAngle = 0;
        if (spline.Weights.IsEmpty)
            return false;
        var domain = new ParameterInterval(spline.DomainStart, spline.DomainEnd);
        if (!Circle3d.TryCreateThroughPoints(At(0), At(1d / 3), At(2d / 3), out circle))
            return false;
        var frame = circle.Frame;
        var radius = circle.Radius;
        var reach = 1e-9 * (radius + frame.Origin.OffsetFrom(default).Length);
        var last = 0d;
        for (var i = 1; i <= samples; i++)
        {
            var point = frame.ToLocal(At(i / (double)samples));
            if (!OnCircle(point))
                return false;
            var angle = Math.Atan2(point.Y, point.X);
            var step = AngleDifference(angle, last);
            if (step < -1e-9)
                return false;
            sweptAngle += step;
            last = angle;
        }
        // Check short knot spans that the uniform stations can miss.
        var knots = spline.Knots;
        for (var i = spline.Degree; i < knots.Length - spline.Degree - 1; i++)
        {
            var a = knots[i];
            var b = knots[i + 1];
            if (a < b && (!OnCircle(frame.ToLocal(spline.Evaluate(a))) ||
                !OnCircle(frame.ToLocal(spline.Evaluate(a * .5 + b * .5)))))
                return false;
        }
        return true;

        Point3d At(double fraction) => spline.Evaluate(domain.Evaluate(fraction),
            fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
        bool OnCircle(Point3d point) => Math.Abs(point.Z) <= reach &&
            Math.Abs(double.Hypot(point.X, point.Y) - radius) <= reach;
    }

    private static bool TryCanonicalTorus(PlacedRevolutionSurface3d revolution, Circle3d circle,
        out TorusSurface3d? torus, out bool reverses)
    {
        torus = null;
        reverses = false;
        var axis = revolution.UnitAxis;
        var origin = revolution.AxisOrigin;
        var normal = circle.Frame.ZAxis;
        var offset = circle.Center.OffsetFrom(origin);
        var scale = 1 + offset.Length + circle.Radius;
        if (Math.Abs(normal.Dot(axis)) > 1e-12 || Math.Abs(offset.Dot(normal)) > 1e-12 * scale)
            return false;
        var foot = origin.Along(axis, offset.Dot(axis));
        var radial = circle.Center.OffsetFrom(foot);
        var major = radial.Length;
        if (!(major > circle.Radius * (1 + 1e-9)) || !radial.TryNormalizeDirection(out var x) ||
            !Frame3d.TryCreate(foot, x, axis.Cross(x), out var frame))
            return false;
        var tangent = axis.Cross(circle.Evaluate(0).OffsetFrom(origin));
        reverses = tangent.Cross(circle.Frame.YAxis).Dot(circle.Frame.XAxis) < 0;
        torus = new(frame, major, circle.Radius);
        return true;
    }

    private static ISurface3d OffsetAnalyticSupport(ulong id, ISurface3d surface, double distance)
    {
        const double minimumRadius = 1e-9;
        switch (surface)
        {
            case PlanarSurface3d plane when plane.AxisU.TryNormalizeDirection(out var u) &&
                plane.AxisV.TryNormalizeDirection(out var v) && u.Cross(v).TryNormalizeDirection(out var normal):
                return new PlanarSurface3d(plane.Origin.Along(normal, distance), plane.AxisU, plane.AxisV);
            case CylinderSurface3d cylinder:
                var cylinderRadius = cylinder.Radius + distance;
                if (cylinderRadius > minimumRadius && double.IsFinite(cylinderRadius))
                    return new CylinderSurface3d(cylinder.Frame, cylinderRadius);
                break;
            case SphereSurface3d sphere:
                var sphereRadius = sphere.Radius + distance;
                if (sphereRadius > minimumRadius && double.IsFinite(sphereRadius))
                    return new SphereSurface3d(sphere.Frame, sphereRadius);
                break;
            case ConeSurface3d cone:
                var radius = cone.RadiusAtOrigin + distance / Math.Cos(cone.HalfAngleRadians);
                if (radius >= 0 && double.IsFinite(radius))
                    return new ConeSurface3d(cone.Frame, radius, cone.HalfAngleRadians);
                break;
            case TorusSurface3d torus:
                var minor = torus.MinorRadius + distance;
                if (minor > minimumRadius && minor < torus.MajorRadius)
                    return new TorusSurface3d(torus.Frame, torus.MajorRadius, minor, torus.TubeStartRadians);
                break;
            default:
                throw new NotSupportedException($"STEP offset surface #{id} requires a supported analytic basis for face assembly.");
        }
        throw new StepGeometryException(id, "The offset collapses its analytic surface or crosses its axis.");
    }
}
