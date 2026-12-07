// Adapts revolution_of, conic_side_arc, clip_form, and crossing in SolidCore's topology/swept.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static PlacedRevolutionSurface3d BoundRevolvedFace(ulong id, PlacedRevolutionSurface3d revolution,
        StepFaceBounds bounds, StepFaceTopology topology, out bool flips)
    {
        var trim = revolution.Profile as StepTrimmedCurve;
        var profile = trim is null ? revolution.Profile : SpatialBasis(trim.Basis);
        flips = trim is { SenseAgreement: false };
        if (profile is BSplineCurve or Polyline3d)
        {
            var spline = profile as BSplineCurve ?? PolylineSupportSpline(id, (Polyline3d)profile);
            if (trim is not null)
                spline = spline.Extract(trim.Interval);
            return new(spline, revolution.AxisOrigin, revolution.AxisDirection, revolution.Placement, revolution.ProfileParameterFirst);
        }
        if (profile is not (Line3d or Circle3d or Ellipse3d or Parabola3d or Hyperbola3d))
            return revolution;

        var points = SweepBoundaryPoints(bounds, topology);
        if (points.Length == 0)
            throw new StepGeometryException(id, "A revolved face requires boundary points.");
        var origin = revolution.AxisOrigin;
        var axis = revolution.UnitAxis;
        var probe = trim is null ? new[] { -1d, 0, .5, 1, 2, 3, 4, 5 } : [trim.Interval.Midpoint];
        var radial = probe.Select(t => Radial(ProfilePoint(profile, t))).MaxBy(offset => offset.Length);
        if (!radial.TryNormalizeDirection(out var meridian))
            throw new StepGeometryException(id, "The revolution profile lies on its axis.");

        var mid = trim?.Interval.Midpoint ?? ProfileParameter(points[points.Length / 2]);
        if (!Radial(ProfilePoint(profile, mid)).TryNormalizeDirection(out var side))
            side = meridian;

        BSplineCurve bounded;
        if (profile is Circle3d or Ellipse3d)
        {
            var span = trim?.Interval ?? ReadClosedProfileSpan(bounds, topology, ProfileParameter);
            var near = trim?.Interval.Midpoint ?? (span.Length >= Math.Tau ? span.Min +
                PeriodicParameterMath.PositiveRemainder(mid - span.Min, Math.Tau) : span.Midpoint);
            var arc = ConicAxisArc(profile, origin, axis, side, near);
            bounded = ClosedConicSpline(id, profile, arc ?? span, clip: arc.HasValue);
        }
        else
        {
            var span = trim?.Interval ?? ProfileRange(points);
            var extended = trim is null ? AddProfileMargin(span) : span;
            var start = FirstAxisCrossing(SignedSide, span.Min, extended.Min);
            var end = FirstAxisCrossing(SignedSide, span.Max, extended.Max);
            var interval = new ParameterInterval(start, end);
            bounded = profile switch
            {
                Line3d line => BoundExtrusionLine(id, line, interval),
                Parabola3d parabola => parabola.ToBSplineCurve(interval),
                Hyperbola3d hyperbola => BoundHyperbolaExtrusion(id, hyperbola, interval),
                _ => throw new InvalidOperationException("The revolution profile has no bounded spline."),
            };
        }
        return new(bounded, origin, revolution.AxisDirection, revolution.Placement, revolution.ProfileParameterFirst);

        Vector3d Radial(Point3d point)
        {
            var offset = point.OffsetFrom(origin);
            return offset.Subtract(axis.Scale(offset.Dot(axis)));
        }

        double SignedSide(double t) => ProfilePoint(profile, t).OffsetFrom(origin).Dot(side);

        double ProfileParameter(Point3d point)
        {
            var height = point.OffsetFrom(origin).Dot(axis);
            var distance = Radial(point).Length;
            var atHeight = origin.Along(axis, height);
            var first = atHeight.Along(meridian, distance);
            var last = atHeight.Along(meridian, -distance);
            var a = MeridianParameter(profile, first);
            var b = MeridianParameter(profile, last);
            return ProfilePoint(profile, a).OffsetFrom(first).Length <= ProfilePoint(profile, b).OffsetFrom(last).Length ? a : b;
        }

        ParameterInterval ProfileRange(Point3d[] boundary)
        {
            var range = new ParameterInterval(ProfileParameter(boundary[0]));
            foreach (var point in boundary)
                range = range.Include(ProfileParameter(point));
            return range;
        }
    }

    private static double MeridianParameter(ICurve3d profile, Point3d point) => profile switch
    {
        Line3d line => point.OffsetFrom(line.Origin).Dot(line.Direction) / line.Direction.LengthSquared,
        Circle3d circle => ConicAngle(circle.Frame.ToLocal(point), circle.Radius, circle.Radius),
        Ellipse3d ellipse => ConicAngle(ellipse.Frame.ToLocal(point), ellipse.XRadius, ellipse.YRadius),
        Parabola3d parabola => parabola.GetParameterCandidate(point),
        Hyperbola3d hyperbola => hyperbola.GetParameterCandidate(point),
        _ => throw new InvalidOperationException("The profile has no meridian parameter."),
    };

    private static double ConicAngle(Point3d local, double radiusX, double radiusY) =>
        Math.Atan2(local.Y / radiusY, local.X / radiusX);

    private static StepPole? RevolutionPole(PlacedRevolutionSurface3d revolution, double parameter, double tolerance)
    {
        var offset = revolution.Profile.Evaluate(parameter).OffsetFrom(revolution.AxisOrigin);
        var axis = revolution.UnitAxis;
        var reach = Math.Min(tolerance, 1e-9 * (1 + offset.Length));
        if (offset.Cross(axis).Length > reach)
            return null;
        return new(revolution.Placement.Transform(revolution.AxisOrigin.Along(axis, offset.Dot(axis))), parameter);
    }

    private static Point3d ProfilePoint(ICurve3d profile, double parameter) => profile switch
    {
        Parabola3d p => p.Frame.EvaluatePlane(new(p.FocalDistance * parameter * parameter, 2 * p.FocalDistance * parameter)),
        Hyperbola3d h => h.Frame.EvaluatePlane(new(h.SemiAxis * Math.Cosh(parameter), h.SemiImaginaryAxis * Math.Sinh(parameter))),
        _ => profile.Evaluate(parameter),
    };

    private static ParameterInterval? ConicAxisArc(ICurve3d profile, Point3d axisOrigin, Vector3d axis,
        Vector3d side, double near)
    {
        var (frame, xRadius, yRadius) = profile is Circle3d circle
            ? (circle.Frame, circle.Radius, circle.Radius)
            : (((Ellipse3d)profile).Frame, ((Ellipse3d)profile).XRadius, ((Ellipse3d)profile).YRadius);
        var center = frame.Origin.OffsetFrom(axisOrigin);
        if (Math.Abs(axis.Dot(frame.ZAxis)) > 1e-12 || Math.Abs(center.Dot(frame.ZAxis)) > 1e-12 * (1 + center.Length))
            return null;
        var x = xRadius * frame.XAxis.Dot(side);
        var y = yRadius * frame.YAxis.Dot(side);
        var amplitude = double.Hypot(x, y);
        var ratio = -center.Dot(side) / amplitude;
        if (!(amplitude > 0 && ratio >= -1 && ratio < 1))
            return null;
        var phase = Math.Atan2(y, x);
        var middle = near + AngleDifference(phase, near);
        var half = Math.Acos(ratio);
        return new(middle - half, middle + half);
    }

    private static double FirstAxisCrossing(Func<double, double> side, double from, double to)
    {
        if (from == to)
            return to;
        const int samples = 128;
        var left = from;
        var initial = side(left);
        if (initial == 0)
            return left;
        for (var i = 1; i <= samples; i++)
        {
            var right = from + (to - from) * (i / (double)samples);
            var value = side(right);
            if (value == 0)
                return right;
            if ((value > 0) != (initial > 0))
            {
                for (var j = 0; j < 64; j++)
                {
                    var middle = .5 * left + .5 * right;
                    if (middle == left || middle == right)
                        break;
                    if ((side(middle) > 0) == (initial > 0))
                        left = middle;
                    else
                        right = middle;
                }
                return right;
            }
            left = right;
        }
        return to;
    }
}
