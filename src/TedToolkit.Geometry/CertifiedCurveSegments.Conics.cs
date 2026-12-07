using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static partial class CertifiedCurveSegments
{
    private static readonly Interval HalfPi = Interval.Outward(Math.PI / 2, Math.PI / 2);

    internal static bool TryReadAngular(ParameterInterval interval, double phase, out List<RoundedSplineControl[]> nets)
    {
        nets = [];
        return AppendPeriodicConic(Frame3d.Identity, 1, 1, interval, 0, nets, phase);
    }

    private static bool AppendPeriodicConic(Frame3d frame, double xRadius, double yRadius, ParameterInterval interval,
        int depth, List<RoundedSplineControl[]> nets, double phase = 0)
    {
        if (interval.Length < Math.BitIncrement(Math.Tau))
            return AppendConic(frame, xRadius, yRadius, interval, depth, nets, phase: phase);

        var quarterWeight = Math.Sqrt(.5);
        var weight = Interval.Outward(quarterWeight, quarterWeight);
        (double X, double Y)[] cardinal = [(1, 0), (0, 1), (-1, 0), (0, -1), (1, 0)];
        for (var i = 0; i < cardinal.Length - 1; i++)
        {
            var a = cardinal[i];
            var b = cardinal[i + 1];
            if (!AppendBezier([
                Map(frame, xRadius, yRadius, (a.Y, a.X), 1),
                Map(frame, xRadius, yRadius, ((a.Y + b.Y) * weight, (a.X + b.X) * weight), weight),
                Map(frame, xRadius, yRadius, (b.Y, b.X), 1),
            ], depth, nets))
                return false;
        }
        return true;
    }

    private static bool AppendEllipticalArc(EllipticalArc3d arc, ParameterInterval range, int depth,
        List<RoundedSplineControl[]> nets)
    {
        var ellipse = arc.Ellipse;
        var (start, end) = arc.EndpointDirections;
        if (arc.SweepRadians == 0)
            return AppendBezier([Map(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, (start.Y, start.X), 1)], 0, nets);
        if (range.Min == 1)
            return AppendBezier([Map(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, (end.Y, end.X), 1)], 0, nets);
        if (!AppendConic(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, range, depth, nets, arc.SweepRadians, start))
            return false;
        // The polar-angle constructor retains the authored endpoint direction.
        // Enclose it explicitly in addition to the limit of the rotated arc.
        return range.Max != 1 ||
            AppendBezier([Map(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, (end.Y, end.X), 1)], 0, nets);
    }

    private static bool AppendConic(Frame3d frame, double xRadius, double yRadius, ParameterInterval parameters,
        int depth, List<RoundedSplineControl[]> nets, double angularScale = 1, Vector2d? initialDirection = null,
        double phase = 0)
    {
        var sweep = parameters.Length * Math.Abs(angularScale);
        if (parameters.Length == 0)
            return TrySinCos(ReadAngle(parameters.Min), out var value) && AppendBezier([ReadControl(value, 1)], 0, nets);
        if (!(sweep > 0 && sweep <= Math.Tau))
            return false;
        var count = (int)Math.Ceiling(sweep / (Math.PI / 2));
        var from = parameters.Min;
        var fromAngle = ReadAngle(from);
        if (!TrySinCos(fromAngle, out var first))
            return false;
        for (var i = 1; i <= count; i++)
        {
            var to = parameters.Evaluate((double)i / count);
            var toAngle = ReadAngle(to);
            var half = (toAngle - fromAngle) * .5;
            var middle = fromAngle + half;
            if (to <= from || !TrySinCos(toAngle, out var last) || !TrySinCos(middle, out var mid) ||
                !TrySinCos(half, out var angle) || !(angle.Cos.Low > 0))
                return false;
            if (!AppendBezier([ReadControl(first, 1), ReadControl(mid, angle.Cos), ReadControl(last, 1)], depth, nets))
                return false;
            from = to;
            fromAngle = toAngle;
            first = last;
        }
        return true;

        Interval ReadAngle(double parameter) => (angularScale == 1 ? (Interval)parameter : (Interval)parameter * angularScale) + phase;

        RoundedSplineControl ReadControl((Interval Sin, Interval Cos) direction, Interval weight)
        {
            var (sin, cos) = direction;
            if (initialDirection is { } start)
                direction = (start.Y * cos + start.X * sin, start.X * cos - start.Y * sin);
            return Map(frame, xRadius, yRadius, direction, weight);
        }
    }

    private static RoundedSplineControl Map(Frame3d frame, double xRadius, double yRadius,
        (Interval Sin, Interval Cos) direction, Interval weight)
    {
        // The middle homogeneous direction is the conic midpoint prior to the affine map.
        return MapLocal(frame, direction.Cos * xRadius, direction.Sin * yRadius, weight);
    }

    private static RoundedSplineControl MapLocal(Frame3d frame, Interval x, Interval y, Interval weight) =>
        new(frame.Origin.X * weight + frame.XAxis.X * x + frame.YAxis.X * y,
            frame.Origin.Y * weight + frame.XAxis.Y * x + frame.YAxis.Y * y,
            frame.Origin.Z * weight + frame.XAxis.Z * x + frame.YAxis.Z * y, weight);

    private static bool AppendParabola(Parabola3d curve, ParameterInterval range, int depth, List<RoundedSplineControl[]> nets)
    {
        var focus = curve.FocalDistance;
        var from = (Interval)range.Min;
        var to = (Interval)range.Max;
        return AppendBezier([
            MapLocal(curve.Frame, from.Square() * focus, 2 * from * focus, 1),
            MapLocal(curve.Frame, from * to * focus, (from + to) * focus, 1),
            MapLocal(curve.Frame, to.Square() * focus, 2 * to * focus, 1),
        ], depth, nets);
    }

    private static bool AppendHyperbola(Hyperbola3d curve, ParameterInterval range, int depth, List<RoundedSplineControl[]> nets)
    {
        var half = ((Interval)range.Max - range.Min) * .5;
        if (!TrySinhCosh(range.Min, out var start) || !TrySinhCosh(range.Max, out var end) ||
            !TrySinhCosh(range.Min + half, out var midpoint) || !TrySinhCosh(half, out var angle))
            return false;
        return AppendBezier([
            Map(curve.Frame, curve.SemiAxis, curve.SemiImaginaryAxis, start, 1),
            Map(curve.Frame, curve.SemiAxis, curve.SemiImaginaryAxis, midpoint, angle.Cos),
            Map(curve.Frame, curve.SemiAxis, curve.SemiImaginaryAxis, end, 1),
        ], depth, nets);
    }

    internal static bool TrySinCos(Interval angle, out (Interval Sin, Interval Cos) values)
    {
        values = default;
        if (angle == default)
        {
            values = (0, 1);
            return true;
        }
        var quadrant = Math.Round((.5 * angle.Low + .5 * angle.High) / (Math.PI / 2));
        if (!double.IsFinite(quadrant) || Math.Abs(quadrant) > int.MaxValue)
            return false;

        var reduced = angle - quadrant * HalfPi;
        if (!(reduced.Magnitude <= 1))
            return false;
        var (sin, cos) = Series(reduced, -1);
        values = ((int)quadrant & 3) switch
        {
            0 => (sin, cos),
            1 => (cos, 0 - sin),
            2 => (0 - sin, 0 - cos),
            _ => (0 - cos, sin),
        };
        return true;
    }

    internal static bool TrySinhCosh(Interval angle, out (Interval Sin, Interval Cos) values)
    {
        values = default;
        if (!(angle.Magnitude <= 711))
            return false;
        if (angle == default)
        {
            values = (0, 1);
            return true;
        }
        var levels = Math.Max(0, Math.ILogB(angle.Magnitude) + 1);
        var (sinh, cosh) = Series(angle * Math.ScaleB(1, -levels), 1);
        for (var i = 0; i < levels; i++)
            (sinh, cosh) = (2 * sinh * cosh, cosh.Square() + sinh.Square());
        values = (sinh, cosh);
        return double.IsFinite(sinh.Magnitude) && double.IsFinite(cosh.Magnitude);
    }

    private static (Interval Sin, Interval Cos) Series(Interval reduced, int sign)
    {
        var squared = reduced.Square();
        var sinTerm = reduced;
        var sin = sinTerm;
        Interval cosTerm = 1;
        var cos = cosTerm;
        for (var i = 1; i <= 10; i++)
        {
            sinTerm = sinTerm * squared / (sign * 2 * i * (2 * i + 1));
            cosTerm = cosTerm * squared / (sign * 2 * i * (2 * i - 1));
            sin += sinTerm;
            cos += cosTerm;
        }
        // For |reduced| <= 1 the omitted tails are smaller than 2 / 22!,
        // including for the positive series used by the hyperbolic functions.
        var tail = new Interval(-2e-21, 2e-21);
        return (sin + tail, cos + tail);
    }
}
