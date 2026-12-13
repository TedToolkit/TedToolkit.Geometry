namespace TedToolkit.Geometry;

// Bounds the offset of a regular polynomial cubic planar chart in its original parameter.
internal static class RevolvedMeridianOffset
{
    private readonly record struct Pair(RoundedInterval X, RoundedInterval Y)
    {
        internal static Pair Point(Point3d point) => new(point.X, point.Y);
        internal double UpperLength => new RoundedVector3d(X, Y, 0).ScaledLength().High;
        internal RoundedInterval Cross(Pair other) => X * other.Y - Y * other.X;
        internal RoundedInterval Dot(Pair other) => X * other.X + Y * other.Y;
        internal Pair Normal => new(0d - Y, X);
        public static Pair operator +(Pair a, Pair b) => new(a.X + b.X, a.Y + b.Y);
        public static Pair operator -(Pair a, Pair b) => new(a.X - b.X, a.Y - b.Y);
        public static Pair operator *(Pair a, RoundedInterval scale) => new(a.X * scale, a.Y * scale);
    }

    private readonly record struct Cubic(Pair A, Pair B, Pair C, Pair D)
    {
        internal static Cubic Read(ReadOnlySpan<Point3d> p) => new(Pair.Point(p[0]), Pair.Point(p[1]), Pair.Point(p[2]), Pair.Point(p[3]));

        internal (Pair Point, Pair First, Pair Second, Pair Third) Evaluate(RoundedInterval t)
        {
            var s = 1d - t;
            var ab = B - A;
            var bc = C - B;
            var cd = D - C;
            return (A * (s * s * s) + B * (3 * t * s * s) + C * (3 * t * t * s) + D * (t * t * t),
                (ab * s.Square() + bc * (2 * s * t) + cd * t.Square()) * 3,
                ((bc - ab) * s + (cd - bc) * t) * 6,
                (cd - bc - (bc - ab)) * 6);
        }
    }

    internal static bool TryFit(BSplineCurve source, double distance, double tolerance, Point3d? join,
        CancellationToken cancellationToken, out BSplineCurve inset, out double bound)
    {
        inset = null!;
        bound = 0;
        if (!(distance > 0 && tolerance > 0) || source is not { Degree: 3, ControlPoints.Length: 4, Weights.IsEmpty: true } ||
            !source.Knots.SequenceEqual([0, 0, 0, 0, 1, 1, 1, 1]))
            return false;
        foreach (var point in source.ControlPoints)
            if (point.Z != 0)
                return false;
        var cubic = Cubic.Read(source.ControlPoints);
        var controls = new List<Point3d>();
        var knots = new List<double> { 0, 0, 0, 0 };
        var first = Station(0);
        var last = Station(1);
        var maximum = 0d;
        controls.Add(join ?? first.Point);
        if (!Append(0, 1, 0, (controls[0], first.Tangent), last))
            return false;
        knots.Add(1);
        inset = new BSplineCurve(3, controls.ToArray(), knots.ToArray());
        bound = maximum;
        return true;

        (Point3d Point, Vector3d Tangent) Station(double t)
        {
            var jet = source.EvaluateJet(t, t == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            var velocity = jet.FirstDerivative;
            var speed = velocity.Length;
            if (!(speed > 0 && double.IsFinite(speed)))
                throw new ArithmeticException("The meridian has no finite regular tangent.");
            var acceleration = jet.SecondDerivative;
            var curvature = velocity.Cross(acceleration).Z / (speed * speed * speed);
            var unit = new Vector3d(-velocity.Y / speed, velocity.X / speed, 0);
            return (jet.Position.Along(unit, distance), velocity.Scale(1 - distance * curvature));
        }

        bool Append(double a, double b, int depth, (Point3d Point, Vector3d Tangent) start, (Point3d Point, Vector3d Tangent) end)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var width = b - a;
            Point3d[] span = [start.Point, start.Point.Along(start.Tangent, width / 3),
                end.Point.Along(end.Tangent, -width / 3), end.Point];
            if (span[0].Y < span[1].Y && span[1].Y < span[2].Y && span[2].Y < span[3].Y &&
                TryBoundSpan(cubic, span, a, b, distance, out var error) && error <= tolerance)
            {
                controls.Add(span[1]);
                controls.Add(span[2]);
                controls.Add(span[3]);
                knots.AddRange([b, b, b]);
                maximum = Math.Max(maximum, error);
                return true;
            }
            if (depth == 10)
                return false;
            var middle = (a + b) * .5;
            var center = Station(middle);
            return Append(a, middle, depth + 1, start, center) && Append(middle, b, depth + 1, center, end);
        }
    }

    private readonly record struct RegularOffsetJet(Pair Position, Pair Tangent, Pair Acceleration, Pair Jerk,
        RoundedInterval SpeedSquared, RoundedInterval InverseSpeed, RoundedInterval Stretch)
    {
        internal Pair OffsetPoint(double distance) => Position + Tangent.Normal * (distance * InverseSpeed);
        internal Pair OffsetTangent => Tangent * Stretch;
    }

    private static bool TryBoundSpan(Cubic source, ReadOnlySpan<Point3d> fit, double a, double b, double distance,
        out double error)
    {
        error = 0;
        if (!TryReadRegularJet(source, new(a, b), distance, out var interval) ||
            !TryReadRegularJet(source, a, distance, out var first) ||
            !TryReadRegularJet(source, b, distance, out var last))
            return false;

        var width = ((RoundedInterval)b).TightSubtract(a);
        var third = width.TightDivide(3);
        var start = first.OffsetPoint(distance);
        var end = last.OffsetPoint(distance);
        Span<Pair> ideal = stackalloc Pair[]
        {
            start, start + first.OffsetTangent * third, end - last.OffsetTangent * third, end,
        };
        var roundedControls = 0d;
        for (var i = 0; i < fit.Length; i++)
            roundedControls = Math.Max(roundedControls, (Pair.Point(fit[i]) - ideal[i]).UpperLength);

        // The coordinate-wise cubic Hermite remainder is at most h^4/384 times
        // the fourth derivative bound. A Bernstein hull covers the stored control
        // errors against the ideal interpolant, including a held junction.
        var fourth = ReadOffsetFourthDerivative(interval, distance).UpperLength;
        var remainder = width.Square().Square().TightMultiply(fourth).TightDivide(384);
        error = remainder.TightAdd(roundedControls).High;
        return double.IsFinite(error);
    }

    private static Pair ReadOffsetFourthDerivative(RegularOffsetJet jet, double distance)
    {
        var (t, a, j) = (jet.Tangent, jet.Acceleration, jet.Jerk);
        var w1 = 2 * t.Dot(a);
        var w2 = 2 * (a.Dot(a) + t.Dot(j));
        var w3 = 6 * a.Dot(j);
        var w4 = 6 * j.Dot(j);

        // Derivatives of x^(-1/2) at W. Compose them with W=T·T.
        var inverseW = ((RoundedInterval)1).TightDivide(jet.SpeedSquared);
        var f1 = -.5 * jet.InverseSpeed * inverseW;
        var f2 = -1.5 * f1 * inverseW;
        var f3 = -2.5 * f2 * inverseW;
        var f4 = -3.5 * f3 * inverseW;
        var w1Squared = w1.Square();
        var g2 = f2 * w1Squared + f1 * w2;
        var g3 = f3 * w1Squared * w1 + 3 * f2 * w1 * w2 + f1 * w3;
        var g4 = f4 * w1Squared.Square() + 6 * f3 * w1Squared * w2 +
            3 * f2 * w2.Square() + 4 * f2 * w1 * w3 + f1 * w4;

        // The meridian is cubic and T is quadratic. Their higher derivatives vanish.
        return (t.Normal * g4 + a.Normal * (4 * g3) + j.Normal * (6 * g2)) * distance;
    }

    private static bool TryReadRegularJet(Cubic source, RoundedInterval t, double distance, out RegularOffsetJet result)
    {
        result = default;
        var curve = source.Evaluate(t);
        var speed2 = curve.First.X.Square() + curve.First.Y.Square();
        if (!speed2.IsFinite || !(speed2.Low > 0 && curve.First.Y.Low > 0))
            return false;
        var speed = RoundedInterval.Outward(Math.Sqrt(speed2.Low), Math.Sqrt(speed2.High));
        var inverseSpeed = ((RoundedInterval)1).TightDivide(speed);
        var curvature = curve.First.Cross(curve.Second).TightDivide(speed2 * speed);
        var stretch = 1d - (RoundedInterval)distance * curvature;
        if (!stretch.IsFinite || !(stretch.Low > 0))
            return false;
        result = new(curve.Point, curve.First, curve.Second, curve.Third, speed2, inverseSpeed, stretch);
        return true;
    }
}
