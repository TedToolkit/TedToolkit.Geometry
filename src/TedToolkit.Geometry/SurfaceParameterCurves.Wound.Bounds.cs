// Adapts the lift certificate in SolidCore's assembly/wound.rs and blend/fillet_section/certificate.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    private const double QuarterSlack = 1e-9;
    private static readonly double QuarterTangent = Math.Tan(Math.PI / 8);

    private static (double Bound, double Quarter) BoundWoundLift(WoundAxis axis, WoundSource source, WoundEnd start, WoundEnd end)
    {
        var width = end.Parameter - start.Parameter;
        var jet = source.Enclose(start.Parameter, end.Parameter);
        var x = new Interval[4];
        var y = new Interval[4];
        var dx = new Interval[4];
        var dy = new Interval[4];
        for (var i = 0; i < 4; i++)
        {
            x[i] = jet[i].X;
            y[i] = jet[i].Y;
            dx[i] = jet[i + 1].X * (i + 1);
            dy[i] = jet[i + 1].Y * (i + 1);
        }
        var den = Convolve(x, x);
        var yy = Convolve(y, y);
        var xy = Convolve(x, dy);
        var yx = Convolve(y, dx);
        den[0] = x[0].Square() + y[0].Square();
        if (!(den[0].Low > 0))
            return (double.PositiveInfinity, double.NaN);
        for (var k = 1; k < den.Length; k++)
            den[k] += yy[k];
        var rate = new Interval[4];
        for (var k = 0; k < rate.Length; k++)
        {
            var term = xy[k] - yx[k];
            for (var j = 1; j <= k; j++)
                term -= den[j] * rate[k - j];
            rate[k] = term / den[0];
        }
        var angleTravel = new Interval(0, width) * rate[0];
        if (!(angleTravel.Magnitude < Math.PI) ||
            !(end.Theta >= start.Theta + angleTravel.Low - QuarterSlack &&
              end.Theta <= start.Theta + angleTravel.High + QuarterSlack))
            return (double.PositiveInfinity, double.NaN);
        var angles = rate[0].Low > 0 || rate[0].High < 0
            ? new Interval(Math.Min(start.Theta, end.Theta), Math.Max(start.Theta, end.Theta))
            : start.Theta + angleTravel;
        var quarter = Math.Ceiling((angles.Low + QuarterSlack) / ConicSplineForm.QuarterTurn) * ConicSplineForm.QuarterTurn;
        if (quarter < angles.High - QuarterSlack)
            return (double.PositiveInfinity, quarter);

        // The k-th coefficient encloses the k-th derivative divided by k!.
        // tan((theta - quarter)/2 - pi/8) has derivative (1 + tan^2) theta' / 2.
        var tan = new Interval[4];
        tan[0] = Interval.Outward(-QuarterTangent, QuarterTangent);
        for (var k = 0; k < 3; k++)
        {
            var g = Convolve(tan, tan);
            g[0] += 1;
            tan[k + 1] = Convolve(g, rate)[k] / (2 * (k + 1));
        }
        var slope = Convolve(tan, tan);
        slope[0] += 1;
        var u4 = Convolve(slope, rate)[3].Magnitude * 1.5 / QuarterTangent;
        var v4 = jet[4].Z.Magnitude * 24;
        var factor = Math.Pow(width, 4) / 384;
        var heights = start.V + new Interval(0, width) * jet[1].Z;
        var radius = (axis.Radius + (heights + new Interval(-factor * v4, factor * v4)) * axis.Slope).Magnitude;
        var bound = (radius * (4 * QuarterTangent) * u4 + double.Hypot(1, axis.Slope) * v4) * factor * 1.000001;
        return (bound, double.NaN);
    }

    private static Interval[] Convolve(Interval[] left, Interval[] right)
    {
        var result = new Interval[4];
        for (var k = 0; k < result.Length; k++)
            for (var j = 0; j <= k; j++)
                result[k] += left[j] * right[k - j];
        return result;
    }

    private readonly record struct IntervalVector(Interval X, Interval Y, Interval Z, Interval W = default)
    {
        public IntervalVector Hull(IntervalVector b) => new(X.Hull(b.X), Y.Hull(b.Y), Z.Hull(b.Z), W.Hull(b.W));
        public static IntervalVector operator +(IntervalVector a, IntervalVector b) =>
            new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);
        public static IntervalVector operator -(IntervalVector a, IntervalVector b) =>
            new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.W - b.W);
        public static IntervalVector operator *(IntervalVector a, Interval b) => new(a.X * b, a.Y * b, a.Z * b, a.W * b);
        public static IntervalVector operator /(IntervalVector a, Interval b) => new(a.X / b, a.Y / b, a.Z / b, a.W / b);
    }

    private abstract class WoundSource
    {
        public virtual ReadOnlySpan<double> Knots => [];
        public abstract IntervalVector[] Enclose(double start, double end);

        public static WoundSource? Create(ICurve3d curve, Frame3d frame) => curve switch
        {
            BSplineCurve spline => new WoundSpline(spline.ToHomogeneousCurve(), frame),
            HomogeneousBSplineCurve homogeneous => new WoundSpline(homogeneous, frame),
            LineSegment3d line => new WoundLine(LocalPoint(line.Start, frame), LocalPoint(line.End, frame) - LocalPoint(line.Start, frame)),
            Line3d line => new WoundLine(LocalPoint(line.Origin, frame), LocalDirection(line.Direction, frame)),
            Circle3d circle => ReadConic(circle.Frame, circle.Radius, circle.Radius, 0, 1, frame),
            CircularArc3d arc => ReadConic(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, 0, 1, frame),
            Ellipse3d ellipse => ReadConic(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, 0, 1, frame),
            EllipticalArc3d arc => ReadConic(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius,
                arc.StartAngleRadians, arc.SweepRadians, frame),
            _ => null,
        };

        private static WoundConic ReadConic(Frame3d conic, double rx, double ry, double phase, double speed, Frame3d frame) =>
            new(LocalPoint(conic.Origin, frame), LocalDirection(conic.XAxis, frame) * rx,
                LocalDirection(conic.YAxis, frame) * ry, phase, speed);

        protected static IntervalVector LocalPoint(Point3d point, Frame3d frame) =>
            Local(new IntervalVector(point.X, point.Y, point.Z) - new IntervalVector(frame.Origin.X, frame.Origin.Y, frame.Origin.Z), frame);

        private static IntervalVector LocalDirection(Vector3d direction, Frame3d frame) =>
            Local(new(direction.X, direction.Y, direction.Z), frame);

        protected static IntervalVector Local(IntervalVector a, Frame3d frame)
        {
            return new(Dot(frame.XAxis), Dot(frame.YAxis), Dot(frame.ZAxis), a.W);
            Interval Dot(Vector3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        }
    }

    private sealed class WoundLine(IntervalVector origin, IntervalVector direction) : WoundSource
    {
        public override IntervalVector[] Enclose(double start, double end) => [origin + direction * new Interval(start, end),
            direction, default, default, default];
    }

    private sealed class WoundConic(IntervalVector origin, IntervalVector x, IntervalVector y, double phase, double speed) : WoundSource
    {
        public override IntervalVector[] Enclose(double start, double end)
        {
            var angle = phase + new Interval(start, end) * speed;
            var middle = angle.Low * .5 + angle.High * .5;
            var (sin, cos) = Math.SinCos(middle);
            var reach = Math.BitIncrement(Math.Max(middle - angle.Low, angle.High - middle)) + 4e-16;
            var s = Interval.Outward(Math.Max(-1, sin - reach), Math.Min(1, sin + reach));
            var c = Interval.Outward(Math.Max(-1, cos - reach), Math.Min(1, cos + reach));
            var point = x * c + y * s;
            var tangent = y * c - x * s;
            var squared = (Interval)speed * speed;
            return [origin + point, tangent * speed, point * squared / -2,
                tangent * squared * speed / -6, point * squared * squared / 24];
        }
    }

    private sealed class WoundSpline : WoundSource
    {
        private readonly HomogeneousBSplineCurve _spline;
        private readonly IntervalVector[][] _derivatives;

        public WoundSpline(HomogeneousBSplineCurve spline, Frame3d frame)
        {
            _spline = spline;
            var p = spline.Degree;
            var knots = spline.Knots;
            _derivatives = new IntervalVector[p + 1][];
            _derivatives[0] = new IntervalVector[spline.ControlPoints.Length];
            var origin = new IntervalVector(frame.Origin.X, frame.Origin.Y, frame.Origin.Z);
            for (var i = 0; i < _derivatives[0].Length; i++)
            {
                var h = spline.ControlPoints[i];
                _derivatives[0][i] = Local(new IntervalVector(h.Numerator.X, h.Numerator.Y, h.Numerator.Z, h.Weight)
                    - origin * h.Weight, frame);
            }
            for (var order = 1; order <= p; order++)
            {
                var previous = _derivatives[order - 1];
                var next = new IntervalVector[previous.Length - 1];
                for (var i = 0; i < next.Length; i++)
                {
                    if (knots[i + p + 1] > knots[i + order])
                        next[i] = (previous[i + 1] - previous[i]) * (p - order + 1) /
                                  ((Interval)knots[i + p + 1] - knots[i + order]);
                }
                _derivatives[order] = next;
            }
        }

        public override ReadOnlySpan<double> Knots => _spline.Knots;

        public override IntervalVector[] Enclose(double start, double end)
        {
            var p = _spline.Degree;
            var knots = _spline.Knots;
            var first = SplineBasis.FindSpan(knots, p, start);
            var last = SplineBasis.FindSpan(knots, p, end, SplineKnotSide.Left);
            var range = new IntervalVector[5];
            var middleJet = new IntervalVector[p + 1];
            var work = new IntervalVector[p + 1];
            var local = new IntervalVector[5];
            var found = false;
            for (var span = first; span <= last; span++)
            {
                var lo = Math.Max(start, knots[span]);
                var hi = Math.Min(end, knots[span + 1]);
                if (!(hi > lo))
                    continue;
                var mid = lo + .5 * (hi - lo);
                var delta = new Interval(lo, hi) - mid;
                for (var order = 0; order <= p; order++)
                    middleJet[order] = EvaluateDerivative(span, order, mid, work);
                Array.Clear(local);
                var factorial = 1d;
                for (var order = 0; order <= Math.Min(p, 4); order++)
                {
                    if (order > 1)
                        factorial *= order;
                    var value = middleJet[p];
                    for (var high = p - 1; high >= order; high--)
                        value = middleJet[high] + (value * delta) / (high - order + 1);
                    local[order] = value / factorial;
                }
                // Divide the normalized derivative series of the numerator by the weight series.
                var projected = new IntervalVector[5];
                for (var order = 0; order < projected.Length; order++)
                {
                    var v = local[order] with { W = default };
                    for (var j = 1; j <= order; j++)
                        v -= projected[order - j] * local[j].W;
                    projected[order] = v / local[0].W;
                    range[order] = found ? range[order].Hull(projected[order]) : projected[order];
                }
                found = true;
            }
            if (!found)
                throw new ArithmeticException("No spline span covers the interval.");
            return range;
        }

        private IntervalVector EvaluateDerivative(int span, int order, double t, IntervalVector[] work)
        {
            var p = _spline.Degree;
            var q = p - order;
            var knots = _spline.Knots;
            Array.Copy(_derivatives[order], span - p, work, 0, q + 1);
            for (var level = 1; level <= q; level++)
            {
                for (var j = q; j >= level; j--)
                {
                    var a = knots[span - q + j];
                    var b = knots[span + j - level + 1];
                    var fraction = ((Interval)t - a) / ((Interval)b - a);
                    work[j] = work[j - 1] * (1 - fraction) + work[j] * fraction;
                }
            }
            return work[q];
        }
    }
}
