namespace TedToolkit.Geometry;

public static partial class PlanarProfileRecognition
{
    private static double RoundingRadius(double value) => Math.Max(double.Epsilon,
        .5 * Math.Max(Math.BitIncrement(value) - value, value - Math.BitDecrement(value)));

    private static (double Sum, double Residual) TwoSum(double a, double b)
    {
        var sum = a + b;
        var bPart = sum - a;
        var aPart = sum - bPart;
        var residual = (a - aPart) + (b - bPart);
        if (!(double.IsFinite(sum) && double.IsFinite(residual)))
            throw new ArithmeticException("The ellipse arithmetic exceeds the finite range.");
        return (sum, residual);
    }

    private static double BoundAdd(double a, double b) => a == 0 ? b : b == 0 ? a : Math.BitIncrement(a + b);

    private static double BoundMultiply(double a, double b) => a == 0 || b == 0 ? 0 : Math.BitIncrement(a * b);

    // The exact expression lies within High + Low +/- Radius. The arithmetic retains enough
    // precision to verify a local half-ULP cell without admitting uncertainty from world coordinates.
    internal readonly record struct EllipseScalar
    {
        internal EllipseScalar(double high, double low, double radius)
        {
            if (!(double.IsFinite(high) && double.IsFinite(low) && double.IsFinite(radius) && radius >= 0))
                throw new ArithmeticException("An ellipse expression has no finite enclosure.");
            High = high;
            Low = low;
            Radius = radius;
        }

        internal double High { get; }
        internal double Low { get; }
        private double Radius { get; }
        private double Lower => Math.BitDecrement(Math.BitDecrement(High - Math.Abs(Low)) - Radius);
        private double Magnitude => BoundAdd(BoundAdd(Math.Abs(High), Math.Abs(Low)), Radius);

        internal static EllipseScalar Exact(double value) => new(value, 0, 0);

        public static EllipseScalar operator +(EllipseScalar a, EllipseScalar b)
        {
            var (s, e) = TwoSum(a.High, b.High);
            var (t, f) = TwoSum(a.Low, b.Low);
            var (u, g) = TwoSum(e, t);
            var (v, k) = TwoSum(s, u);
            var (tail, r1) = TwoSum(k, g);
            var (l, r2) = TwoSum(tail, f);
            var (high, low) = TwoSum(v, l);
            return new(high, low, BoundAdd(BoundAdd(a.Radius, b.Radius), BoundAdd(Math.Abs(r1), Math.Abs(r2))));
        }

        public static EllipseScalar operator -(EllipseScalar a, EllipseScalar b) => a + -b;

        public static EllipseScalar operator -(EllipseScalar a) => new(-a.High, -a.Low, a.Radius);

        public static EllipseScalar operator *(EllipseScalar a, EllipseScalar b)
        {
            var p = Product(a.High, b.High) + Product(a.High, b.Low) +
                Product(a.Low, b.High) + Product(a.Low, b.Low);
            var aMagnitude = BoundAdd(Math.Abs(a.High), Math.Abs(a.Low));
            var bMagnitude = BoundAdd(Math.Abs(b.High), Math.Abs(b.Low));
            var uncertainty = BoundAdd(BoundAdd(BoundMultiply(aMagnitude, b.Radius), BoundMultiply(bMagnitude, a.Radius)),
                BoundMultiply(a.Radius, b.Radius));
            return new(p.High, p.Low, BoundAdd(p.Radius, uncertainty));

            static EllipseScalar Product(double x, double y)
            {
                var rounded = x * y;
                var residual = Math.FusedMultiplyAdd(x, y, -rounded);
                var (high, low) = TwoSum(rounded, residual);
                // Even a zero FMA residual carries an underflow allowance.
                return new(high, low, RoundingRadius(residual));
            }
        }

        public static EllipseScalar operator /(EllipseScalar a, EllipseScalar b)
        {
            var lower = Math.BitDecrement(Math.BitDecrement(Math.Abs(b.High) - Math.Abs(b.Low)) - b.Radius);
            if (!(lower > 0 && double.IsFinite(lower)))
                throw new ArithmeticException("An ellipse quotient has an unresolved divisor.");
            var estimate = Exact(a.High / b.High);
            var residual = a - estimate * b;
            var (high, low) = TwoSum(estimate.High, (residual.High + residual.Low) / b.High);
            var corrected = new EllipseScalar(high, low, 0);
            return new(high, low, Math.BitIncrement((a - corrected * b).Magnitude / lower));
        }

        internal EllipseScalar SquareRoot()
        {
            if (Lower <= 0)
                throw new ArithmeticException("An ellipse square root is unresolved.");
            var root = Exact(Math.Sqrt(High + Low));
            var denominator = 2 * root.High;
            if (!(denominator > 0 && double.IsFinite(denominator)))
                throw new ArithmeticException("The ellipse square root cannot be corrected.");
            var residual = this - root * root;
            var (high, low) = TwoSum(root.High, (residual.High + residual.Low) / denominator);
            var corrected = new EllipseScalar(high, low, 0);
            if (corrected.Lower <= 0)
                throw new ArithmeticException("The ellipse square root has no positive lower bound.");
            return new(high, low, Math.BitIncrement((this - corrected * corrected).Magnitude / corrected.Lower));
        }

        internal EllipseScalar ExactHalf()
        {
            var high = High * .5;
            var low = Low * .5;
            if (Radius != 0 || high * 2 != High || low * 2 != Low)
                throw new ArithmeticException("An exact ellipse midpoint cannot be represented.");
            (high, low) = TwoSum(high, low);
            return new(high, low, 0);
        }

        internal int? Sign() => this == default ? 0 : Lower > 0 ? 1 : (-this).Lower > 0 ? -1 : null;

        internal bool Fits(double radius) => double.IsFinite(radius) && radius >= 0 && Magnitude <= radius;

        internal bool RoundsTo(double value)
        {
            var exact = Exact(value);
            var lower = (exact + Exact(Math.BitDecrement(value))).ExactHalf();
            var upper = (exact + Exact(Math.BitIncrement(value))).ExactHalf();
            return (this - lower).Sign() == 1 && (upper - this).Sign() == 1;
        }

        internal static double LocalResolution(double min, double max)
        {
            // A cell at the lower binade cannot grow to absorb a displaced original vertex.
            var lower = (Exact(max) - Exact(min)).ExactHalf().Lower;
            var gap = Math.BitIncrement(lower) - lower;
            var radius = gap * .5;
            if (!(lower > 0 && double.IsFinite(lower) && radius > 0 && double.IsFinite(radius) && radius * 2 == gap))
                throw new ArithmeticException("The original ellipse vertices have no resolved local extent.");
            return radius;
        }
    }

    private readonly record struct EllipsePoint(EllipseScalar X, EllipseScalar Y)
    {
        internal static EllipsePoint Relative(Point2d point, Point2d origin) =>
            new(EllipseScalar.Exact(point.X) - EllipseScalar.Exact(origin.X),
                EllipseScalar.Exact(point.Y) - EllipseScalar.Exact(origin.Y));

        internal Vector2d Estimate => new(X.High + X.Low, Y.High + Y.Low);

        public static EllipsePoint operator +(EllipsePoint a, EllipsePoint b) => new(a.X + b.X, a.Y + b.Y);
        public static EllipsePoint operator -(EllipsePoint a, EllipsePoint b) => new(a.X - b.X, a.Y - b.Y);
        public static EllipsePoint operator /(EllipsePoint a, EllipseScalar b) => new(a.X / b, a.Y / b);
        internal EllipseScalar Cross(EllipsePoint other) => X * other.Y - Y * other.X;
        internal bool Fits(Vector2d radius) => X.Fits(radius.X) && Y.Fits(radius.Y);
    }

    private readonly record struct EllipseSupport(EllipseScalar XX, EllipseScalar XY, EllipseScalar YY, EllipseScalar Determinant)
    {
        internal static EllipseSupport Read(ProfileEllipse ellipse)
        {
            var x = EllipseScalar.Exact(ellipse.MajorSemiAxis.X);
            var y = EllipseScalar.Exact(ellipse.MajorSemiAxis.Y);
            var r = EllipseScalar.Exact(ellipse.AxisRatio);
            var xx = x * x;
            var yy = y * y;
            var rr = r * r;
            var a = xx + rr * yy;
            var d = yy + rr * xx;
            var b = x * y * (EllipseScalar.Exact(1) - rr);
            var determinant = a * d - b * b;
            if (a.Sign() != 1 || d.Sign() != 1 || determinant.Sign() != 1)
                throw new ArithmeticException("The ellipse axes have an unresolved metric.");
            return new(a, b, d, determinant);
        }

        internal EllipseScalar Inner(EllipsePoint a, EllipsePoint b) =>
            (YY * a.X * b.X + XX * a.Y * b.Y - XY * (a.X * b.Y + a.Y * b.X)) / Determinant;

        internal EllipsePoint Witness(EllipsePoint original, Vector2d radius)
        {
            var witness = original / Inner(original, original).SquareRoot();
            if (!(witness - original).Fits(radius))
                throw new ArithmeticException("An ellipse vertex cannot be reconstructed inside its local cell.");
            return witness;
        }
    }
}
