namespace TedToolkit.Geometry;

public static partial class PlanarPathExport
{
    private static bool ProveBulgeSupport(Point2d start, Point2d end, double bulge, Point2d center, double radius)
    {
        try
        {
            var from = start.OffsetFrom(center);
            var to = end.OffsetFrom(center);
            var u = Divide(from, radius);
            var v = Divide(to, radius);
            CheckNormal(from.X, from.Y, to.X, to.Y, u.X, u.Y, v.X, v.Y, bulge);
            if (from.X != 0 && u.X == 0 || from.Y != 0 && u.Y == 0 || to.X != 0 && v.X == 0 || to.Y != 0 && v.Y == 0)
                return false;
            var sum = u + v;
            var delta = v - u;
            CheckNormal(sum.X, sum.Y, delta.X, delta.Y);
            var square = Product(bulge, bulge);
            var twice = Product(2, bulge);
            var minus = 1 - square;
            var plus = 1 + square;
            var chord = Product(delta.X, delta.X) + Product(delta.Y, delta.Y);
            CheckNormal(minus, plus, chord, Product(twice, sum.X) - Product(delta.Y, minus),
                Product(twice, sum.Y) + Product(delta.X, minus), Product(chord, Product(plus, plus)) - Product(16, square));
            if (square == 0 || chord == 0)
                return false;

            var b = Math.Abs(bulge);
            var b2 = DownProduct(b, b);
            var above = DownSum(1, b2);
            var centerSize = DownSum(DownProduct(DownProduct(2, b), DownSum(u.MaximumMagnitude, v.MaximumMagnitude)),
                DownProduct(delta.MaximumMagnitude, above));
            var chord2 = DownSum(DownProduct(Math.Abs(delta.X), Math.Abs(delta.X)), DownProduct(Math.Abs(delta.Y), Math.Abs(delta.Y)));
            var radiusSize = DownSum(DownProduct(chord2, DownProduct(above, above)), DownProduct(16, b2));
            var centerAllowance = Math.Min(DownProduct(LowerGamma(21), centerSize), DownProduct(DownProduct(4, b), LowerGamma(21)));
            var radiusAllowance = Math.Min(DownProduct(LowerGamma(19), radiusSize), DownProduct(DownProduct(16, b2), LowerGamma(19)));

            var ux = (new BulgeSupportInterval(start.X) - center.X).DividePositive(radius);
            var uy = (new BulgeSupportInterval(start.Y) - center.Y).DividePositive(radius);
            var vx = (new BulgeSupportInterval(end.X) - center.X).DividePositive(radius);
            var vy = (new BulgeSupportInterval(end.Y) - center.Y).DividePositive(radius);
            var dx = vx - ux;
            var dy = vy - uy;
            var weight = new BulgeSupportInterval(bulge);
            var weight2 = weight * weight;
            var upper = 1 + weight2;
            var lower = 1 - weight2;
            // These are the centre and squared radius residuals on the original unit circle.
            var qx = 2 * weight * (ux + vx) - dy * lower;
            var qy = 2 * weight * (uy + vy) + dx * lower;
            var qr = (dx * dx + dy * dy) * (upper * upper) - 16 * weight2;
            return qx.Fits(centerAllowance) && qy.Fits(centerAllowance) && qr.Fits(radiusAllowance);
        }
        catch (ArithmeticException)
        {
            return false;
        }

        static double Product(double a, double b)
        {
            var product = a * b;
            if ((!double.IsNormal(product) && product != 0) || product == 0 && a != 0 && b != 0)
                throw new ArithmeticException("The bulge support product is unresolved.");
            return product;
        }
    }

    private static void CheckNormal(params ReadOnlySpan<double> values)
    {
        foreach (var value in values)
            if (value != 0 && !double.IsNormal(value))
                throw new ArithmeticException("Bulge support arithmetic overflowed or underflowed.");
    }

    private static double DownSum(double a, double b) => a == 0 ? b : b == 0 ? a : Math.BitDecrement(a + b);
    private static double DownProduct(double a, double b) => a == 0 || b == 0 ? 0 : Math.BitDecrement(a * b);

    private static double LowerGamma(int operations)
    {
        var roundoff = DownProduct(operations, 1.1102230246251565e-16);
        return Math.BitDecrement(roundoff / Math.BitIncrement(1 - roundoff));
    }

    // Normalization starts with the stored positions. FMA captures the product or quotient residual.
    private readonly record struct BulgeSupportInterval
    {
        private BulgeSupportInterval(double low, double high)
        {
            if (!(double.IsFinite(low) && double.IsFinite(high) && low <= high))
                throw new ArithmeticException("The bulge support has no finite enclosure.");
            Low = low;
            High = high;
        }

        internal BulgeSupportInterval(double value) : this(value, value) { }
        private double Low { get; }
        private double High { get; }
        public static implicit operator BulgeSupportInterval(double value) => new(value);

        public static BulgeSupportInterval operator +(BulgeSupportInterval a, BulgeSupportInterval b) =>
            new(Sum(a.Low, b.Low).Low, Sum(a.High, b.High).High);

        public static BulgeSupportInterval operator -(BulgeSupportInterval a, BulgeSupportInterval b) =>
            a + new BulgeSupportInterval(-b.High, -b.Low);

        public static BulgeSupportInterval operator *(BulgeSupportInterval a, BulgeSupportInterval b)
        {
            var x = Product(a.Low, b.Low);
            var y = Product(a.Low, b.High);
            var z = Product(a.High, b.Low);
            var w = Product(a.High, b.High);
            return new(Math.Min(Math.Min(x.Low, y.Low), Math.Min(z.Low, w.Low)),
                Math.Max(Math.Max(x.High, y.High), Math.Max(z.High, w.High)));
        }

        internal BulgeSupportInterval DividePositive(double value) => new(Quotient(Low, value).Low, Quotient(High, value).High);

        internal bool Fits(double bound) => double.IsNormal(bound) && bound > 0 && Low >= -bound && High <= bound;

        private static BulgeSupportInterval Sum(double a, double b)
        {
            var sum = a + b;
            var bPart = sum - a;
            var aPart = sum - bPart;
            return WithResidual(sum, (a - aPart) + (b - bPart), exactZero: true);
        }

        private static BulgeSupportInterval Product(double a, double b)
        {
            var p = a * b;
            if (a == 0 || b == 0 || Math.Abs(a) == 1 || Math.Abs(b) == 1 ||
                double.IsNormal(p) && (PowerOfTwo(a) && double.IsNormal(b) || PowerOfTwo(b) && double.IsNormal(a)))
                return new(p);
            return WithResidual(p, Math.FusedMultiplyAdd(a, b, -p), exactZero: false);
        }

        private static BulgeSupportInterval Quotient(double a, double b)
        {
            var q = a / b;
            if (a == 0 || b == 1 || Math.Abs(a) == b || PowerOfTwo(b) && double.IsNormal(a) && double.IsNormal(q))
                return new(q);
            return WithResidual(q, Math.FusedMultiplyAdd(-q, b, a), exactZero: false);
        }

        private static BulgeSupportInterval WithResidual(double rounded, double residual, bool exactZero)
        {
            if (!double.IsFinite(rounded) || !double.IsFinite(residual))
                throw new ArithmeticException("The bulge support residual is not finite.");
            if (residual == 0 && !exactZero)
                return new(Math.BitDecrement(rounded), Math.BitIncrement(rounded));
            return new(residual < 0 ? Math.BitDecrement(rounded) : rounded, residual > 0 ? Math.BitIncrement(rounded) : rounded);
        }

        private static bool PowerOfTwo(double value) => double.IsNormal(value) &&
            (BitConverter.DoubleToUInt64Bits(value) & ((1UL << 52) - 1)) == 0;
    }
}
