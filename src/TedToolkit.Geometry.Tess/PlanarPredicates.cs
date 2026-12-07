// The orientation and incircle filters follow robust 1.2.0. See NOTICE.

using System.Numerics;

namespace TedToolkit.Geometry.Tess;

// Filter the determinant in double precision, with an exact binary-integer fallback near zero.
internal sealed class PlanarPredicates(IReadOnlyList<Point2d> points)
{
    private readonly List<(BigInteger X, BigInteger Y)> _exact = [];
    private int _power = int.MaxValue;
    private const double MinimumNormal = 2.2250738585072014e-308;

    internal int Orientation(int a, int b, int c)
    {
        var p = points[a];
        var q = points[b];
        var r = points[c];
        if ((p.X == q.X && q.X == r.X) || (p.Y == q.Y && q.Y == r.Y))
            return 0;

        var left = (p.X - r.X) * (q.Y - r.Y);
        var right = (p.Y - r.Y) * (q.X - r.X);
        var determinant = left - right;
        var bound = 3.3306690738754716e-16 * (Math.Abs(left) + Math.Abs(right));
        if (bound >= MinimumNormal && Math.Abs(determinant) > bound)
            return Math.Sign(determinant);

        var (ax, ay) = Difference(a, c);
        var (bx, by) = Difference(b, c);
        return (ax * by - ay * bx).Sign;
    }

    internal int InCircle(int a, int b, int c, int d)
    {
        var origin = points[d];
        var ax = points[a].X - origin.X;
        var ay = points[a].Y - origin.Y;
        var bx = points[b].X - origin.X;
        var by = points[b].Y - origin.Y;
        var cx = points[c].X - origin.X;
        var cy = points[c].Y - origin.Y;

        var ab1 = ax * by;
        var ab2 = ay * bx;
        var bc1 = bx * cy;
        var bc2 = by * cx;
        var ca1 = cx * ay;
        var ca2 = cy * ax;
        var al = ax * ax + ay * ay;
        var bl = bx * bx + by * by;
        var cl = cx * cx + cy * cy;
        var determinant = al * (bc1 - bc2) + bl * (ca1 - ca2) + cl * (ab1 - ab2);
        var bound = 1.1102230246251577e-15 * (al * (Math.Abs(bc1) + Math.Abs(bc2)) +
            bl * (Math.Abs(ca1) + Math.Abs(ca2)) + cl * (Math.Abs(ab1) + Math.Abs(ab2)));
        if (bound >= MinimumNormal && Math.Abs(determinant) > bound)
            return Math.Sign(determinant);

        var (x, y) = Difference(a, d);
        var (u, v) = Difference(b, d);
        var (s, t) = Difference(c, d);
        return ((x * x + y * y) * (u * t - v * s) +
                (u * u + v * v) * (s * y - t * x) +
                (s * s + t * t) * (x * v - y * u)).Sign;
    }

    private (BigInteger X, BigInteger Y) Difference(int a, int b)
    {
        ExtendExactPoints();
        return (_exact[a].X - _exact[b].X, _exact[a].Y - _exact[b].Y);
    }

    // Use the exact lines so several segments crossing at one point share one rounded site.
    internal Point2d Intersection(int a, int b, int c, int d)
    {
        var (ux, uy) = Difference(b, a);
        var (vx, vy) = Difference(d, c);
        var (wx, wy) = Difference(c, a);
        var denominator = ux * vy - uy * vx;
        var fraction = wx * vy - wy * vx;
        var (x, y) = _exact[a];
        return new(RoundRatio(x * denominator + ux * fraction, denominator),
            RoundRatio(y * denominator + uy * fraction, denominator));
    }

    private double RoundRatio(BigInteger numerator, BigInteger denominator)
    {
        if (numerator.IsZero)
            return 0;
        var sign = numerator.Sign * denominator.Sign;
        numerator = BigInteger.Abs(numerator);
        denominator = BigInteger.Abs(denominator);
        var ratioOrder = (int)(numerator.GetBitLength() - denominator.GetBitLength());
        if (ratioOrder >= 0 ? numerator < denominator << ratioOrder : numerator << -ratioOrder < denominator)
            ratioOrder--;
        var exponent = Math.Max(-1074, _power + ratioOrder - 52);
        var shift = _power - exponent;
        if (shift >= 0)
            numerator <<= shift;
        else
            denominator <<= -shift;
        var mantissa = BigInteger.DivRem(numerator, denominator, out var remainder);
        var half = (remainder << 1).CompareTo(denominator);
        if (half > 0 || half == 0 && !mantissa.IsEven)
            mantissa++;
        return Math.ScaleB(sign * (double)mantissa, exponent);
    }

    internal void DiscardLastPoint()
    {
        if (_exact.Count > points.Count)
            _exact.RemoveAt(_exact.Count - 1);
    }

    private void ExtendExactPoints()
    {
        var power = _power;
        for (var i = _exact.Count; i < points.Count; i++)
        {
            var point = points[i];
            if (point.X != 0)
                power = Math.Min(power, Decode(point.X).Power);
            if (point.Y != 0)
                power = Math.Min(power, Decode(point.Y).Power);
        }

        if (power < _power)
            for (var i = 0; i < _exact.Count; i++)
                _exact[i] = (_exact[i].X << (_power - power), _exact[i].Y << (_power - power));
        _power = power;
        for (var i = _exact.Count; i < points.Count; i++)
            _exact.Add((Scale(points[i].X, power), Scale(points[i].Y, power)));
    }

    private static BigInteger Scale(double value, int power)
    {
        if (value == 0)
            return BigInteger.Zero;
        var (mantissa, exponent) = Decode(value);
        return new BigInteger(mantissa) << (exponent - power);
    }

    private static (long Mantissa, int Power) Decode(double value)
    {
        const long hiddenBit = 1L << 52;
        var bits = BitConverter.DoubleToInt64Bits(value);
        var exponent = (int)((bits >> 52) & 0x7ff);
        var mantissa = (bits & (hiddenBit - 1)) | (exponent == 0 ? 0 : hiddenBit);
        return (bits < 0 ? -mantissa : mantissa, Math.Max(1, exponent) - 1075);
    }
}
