namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    private static Func<ParameterInterval, Bounds3d>? GetConicBounds(ICurve3d curve) => curve switch
    {
        Circle3d circle => range => EncloseAngularCurve(curve, range, circle.Frame, circle.Radius, circle.Radius, 0, 1),
        CircularArc3d arc => range => EncloseAngularCurve(curve, range, arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, 0, 1),
        Ellipse3d ellipse => range => EncloseAngularCurve(curve, range, ellipse.Frame, ellipse.XRadius, ellipse.YRadius, 0, 1),
        EllipticalArc3d arc => range => EncloseAngularCurve(curve, range, arc.Ellipse.Frame, arc.Ellipse.XRadius,
            arc.Ellipse.YRadius, arc.StartAngleRadians, arc.SweepRadians),
        Hyperbola3d hyperbola => range => EncloseHyperbola(hyperbola, range),
        _ => null,
    };

    private static Bounds3d EncloseAngularCurve(ICurve3d curve, ParameterInterval domain, Frame3d frame,
        double radiusX, double radiusY, double baseAngle, double angleRate)
    {
        var first = curve.Evaluate(domain.Min);
        var last = curve.Evaluate(domain.Max);
        var angle = Math.FusedMultiplyAdd(angleRate, angleRate >= 0 ? domain.Min : domain.Max, baseAngle);
        var (sine, cosine) = Math.SinCos(angle);
        var reduced = Math.Atan2(sine, cosine);
        var width = Math.Abs(angleRate) * domain.Length;
        var x = ReadAxis(first.X, last.X, frame.Origin.X, frame.XAxis.X, frame.YAxis.X);
        var y = ReadAxis(first.Y, last.Y, frame.Origin.Y, frame.XAxis.Y, frame.YAxis.Y);
        var z = ReadAxis(first.Z, last.Z, frame.Origin.Z, frame.XAxis.Z, frame.YAxis.Z);
        return new(x.Min, y.Min, z.Min, x.Max, y.Max, z.Max);

        (double Min, double Max) ReadAxis(double a, double b, double center, double xAxis, double yAxis)
        {
            var min = Math.Min(a, b);
            var max = Math.Max(a, b);
            var x = xAxis * radiusX;
            var y = yAxis * radiusY;
            var maximumAngle = Math.Atan2(y, x);
            var extent = double.Hypot(x, y);
            if (Includes(maximumAngle))
                max = Math.Max(max, center + extent);
            if (Includes(maximumAngle + Math.PI))
                min = Math.Min(min, center - extent);
            return (min, max);
        }

        bool Includes(double direction)
        {
            var travel = (direction - reduced) % Math.Tau;
            if (travel < 0)
                travel += Math.Tau;
            return travel <= width + CrossingRoundoff || Math.Tau - travel <= CrossingRoundoff;
        }
    }

    private static Bounds3d EncloseHyperbola(Hyperbola3d curve, ParameterInterval domain)
    {
        var box = new Bounds3d(curve.Evaluate(domain.Min), curve.Evaluate(domain.Max));
        var x = curve.Frame.XAxis;
        var y = curve.Frame.YAxis;
        IncludeExtremum(x.X, y.X);
        IncludeExtremum(x.Y, y.Y);
        IncludeExtremum(x.Z, y.Z);
        return box;

        void IncludeExtremum(double axisX, double axisY)
        {
            var ratio = -(axisY * curve.SemiImaginaryAxis) / (axisX * curve.SemiAxis);
            if (!(Math.Abs(ratio) < 1))
                return;
            var parameter = Math.Atanh(ratio);
            if (domain.Min < parameter && parameter < domain.Max)
                box = box.Include(curve.Evaluate(parameter));
        }
    }
}
