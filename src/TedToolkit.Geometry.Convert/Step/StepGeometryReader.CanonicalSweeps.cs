// Adapts spline_circle, canonical, flat_cone, round_cone, and offset in solidcore-step/src/topology/swept.rs. See NOTICE.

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
        if (widest < 0 || !ConeSupportsFit(bounds, topology, frame, 1, tolerance))
            return (cone, false);

        // STEP's normal has axial component -rho * tan(angle), where rho is the signed radius.
        var tangent = Math.Tan(angle);
        var reverses = (radius + height * tangent) * tangent > 0;
        return (new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis), reverses);
    }

    // solidcore-step/src/topology/swept.rs::round_cone. A circle on a
    // single loop can bound the entire run to the apex, even at height zero.
    private static (ISurface3d Surface, bool Reverses) RoundCone(ConeSurface3d cone, StepFaceBounds bounds,
        StepFaceTopology topology, double tolerance)
    {
        var frame = cone.Frame;
        if (!(cone.RadiusAtOrigin > 0))
            return (cone, false);
        if (bounds.Edges is [var loop])
        {
            double turn = 0;
            Point3d? previous = null;
            Point3d first = default;
            foreach (var use in loop)
            {
                var edge = topology.Modeled[use.Edge];
                var interval = edge.Interval;
                for (var i = 0; i < 8; i++)
                {
                    var fraction = i / 8d;
                    var parameter = use.IsReversed ? interval.Max - interval.Length * fraction :
                        interval.Min + interval.Length * fraction;
                    var point = frame.ToLocal(edge.Curve.Evaluate(parameter));
                    if (previous is { } last)
                        turn += ConeTurn(last, point);
                    else
                        first = point;
                    previous = point;
                }
            }
            if (previous is { } end && Math.Abs(turn + ConeTurn(end, first)) >= Math.PI)
                return (cone, false);
        }

        var tangent = Math.Tan(cone.HalfAngleRadians);
        var widest = -1d;
        var height = 0d;
        foreach (var point in SweepBoundaryPoints(bounds, topology))
        {
            var local = frame.ToLocal(point);
            if (!(Math.Abs(local.Z * tangent) <= tolerance))
                return (cone, false);
            var radius = double.Hypot(local.X, local.Y);
            if (radius > widest)
                (widest, height) = (radius, local.Z);
        }
        if (widest < 0 || !ConeSupportsFit(bounds, topology, frame, Math.Abs(tangent), tolerance))
            return (cone, false);
        return (new CylinderSurface3d(frame, cone.RadiusAtOrigin), cone.RadiusAtOrigin + height * tangent < 0);

        static double ConeTurn(Point3d a, Point3d b) =>
            Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y);
    }

    private static bool ConeSupportsFit(StepFaceBounds bounds, StepFaceTopology topology, Frame3d frame,
        double factor, double tolerance)
    {
        foreach (var index in bounds.Edges.SelectMany(loop => loop).Select(use => use.Edge).Distinct())
        {
            var edge = topology.Modeled[index];
            // A trimmed arc retains the support of the authored conic, even
            // after assembly converts its chart to a rational spline.
            var support = topology.Edges[index].CurveLabel is { } label ? BrepConverter.ReadCurve(label) : edge.Curve;
            if (!(ConeSupportHeight(support, edge.Interval, frame, 0) * factor <= tolerance))
                return false;
        }
        return true;
    }

    // swept.rs::support_bound. Sampling alone can miss a boundary's peak.
    // A finite sentinel allows an exactly zero slope to remain zero.
    private static double ConeSupportHeight(ICurve3d curve, ParameterInterval interval, Frame3d frame, int depth)
    {
        double Height(Point3d p) => Math.Abs(frame.ToLocal(p).Z);

        var bound = 0d;
        switch (curve)
        {
            case LineSegment3d or Line3d:
                return Math.Max(Height(curve.Evaluate(interval.Min)), Height(curve.Evaluate(interval.Max)));
            case Circle3d circle:
            {
                var x = frame.ZAxis.Dot(circle.Frame.XAxis);
                var y = frame.ZAxis.Dot(circle.Frame.YAxis);
                return Height(circle.Frame.Origin) + circle.Radius * Math.Sqrt(x * x + y * y);
            }
            case Ellipse3d ellipse:
            {
                var x = ellipse.XRadius * frame.ZAxis.Dot(ellipse.Frame.XAxis);
                var y = ellipse.YRadius * frame.ZAxis.Dot(ellipse.Frame.YAxis);
                return Height(ellipse.Frame.Origin) + Math.Sqrt(x * x + y * y);
            }
            case Polyline3d polyline:
                foreach (var point in polyline.Points)
                    bound = Math.Max(bound, Height(point));
                return bound;
            case BSplineCurve spline:
                foreach (var point in spline.ControlPoints)
                    bound = Math.Max(bound, Height(point));
                return bound;
            case HomogeneousBSplineCurve rational:
                foreach (var control in rational.ControlPoints)
                {
                    if (!(control.Weight > 0) || !control.TryGetCartesianPoint(out var point))
                        return double.MaxValue;
                    bound = Math.Max(bound, Height(point));
                }
                return bound;
            case SurfaceIntersectionCurve3d trace when depth < 8:
                return ConeSupportHeight(trace.Leader, interval, frame, depth + 1) + trace.Tolerance;
            default:
                return double.MaxValue;
        }
    }

    private static (ISurface3d Surface, bool Reverses) CanonicalFaceSupport(ulong id, ISurface3d surface,
        StepFaceBounds bounds, StepFaceTopology topology, double tolerance, bool composed = false)
    {
        switch (surface)
        {
            case StepRectangularTrimmedSurface trimmed:
            {
                var (support, basisFlips) = CanonicalFaceSupport(id, trimmed.Basis, bounds, topology, tolerance, composed);
                return (support, basisFlips ^ trimmed.FlipsBasisNormal);
            }
            case StepOffsetSurface offset:
            {
                var (basis, reverses) = CanonicalFaceSupport(id, offset.Basis, bounds, topology, tolerance, composed: true);
                var moved = OffsetAnalyticSupport(id, basis, reverses ? -offset.Distance : offset.Distance);
                // Each offset changes the reference radius by d / cos(a).
                // Only the fully composed face may be read as a cylinder.
                if (!composed && moved is ConeSurface3d shifted)
                {
                    var (support, flips) = RoundCone(shifted, bounds, topology, tolerance);
                    return (support, reverses ^ flips);
                }
                return (moved, reverses);
            }
            case ConeSurface3d cone:
            {
                var flat = FlattenCone(cone, bounds, topology, tolerance);
                return !composed && flat.Surface is ConeSurface3d
                    ? RoundCone(cone, bounds, topology, tolerance)
                    : flat;
            }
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

    private static bool TryReadSplineCircle(BSplineCurve spline, out Circle3d circle, out double sweptAngle) =>
        TryProveStoredCircle(spline, out circle, out sweptAngle);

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
                    return ConeSurface3d.FromStep(cone.Frame, radius, cone.HalfAngleRadians);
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
