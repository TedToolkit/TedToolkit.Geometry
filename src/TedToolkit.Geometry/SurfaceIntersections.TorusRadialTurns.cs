namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusRadialSection
    {
        private void AddTurnCuts()
        {
            var center = EncodePoint(_toRadial.Origin.AsPoint());
            var vertical = EncodeDirection(_toRadial.Z);
            var east = EncodeDirection(_toRadial.X);
            var north = EncodeDirection(_toRadial.Y);
            var directionScale = Math.Max(1, Math.Max(vertical.MaximumMagnitude, Math.Max(east.MaximumMagnitude, north.MaximumMagnitude)));
            center = center.Divide(directionScale);
            vertical = vertical.Divide(directionScale);
            east = east.Divide(directionScale);
            north = north.Divide(directionScale);
            AddCircularFamilyTurns(_cuts, _sweep, center, vertical, east, north, Major, Minor);
        }
    }

    private static void AddCircularFamilyTurns(List<CircleCut> cuts, double sweep, Vector3d center, Vector3d vertical,
        Vector3d east, Vector3d north, double major, double minor, double cosineHeight = 0,
        Func<int, decimal[][], decimal[][]>? prepare = null)
    {
        var limit = (decimal)Math.Tan(Math.PI / 8);
        for (var quarter = 0; quarter < 4; quarter++)
        {
            var (u, v) = quarter switch
            {
                0 => (east, north),
                1 => (north, east.Scale(-1)),
                2 => (east.Scale(-1), north.Scale(-1)),
                _ => (north.Scale(-1), east),
            };
            var tube = TubePolynomial(center, vertical, u, v, major, minor, cosineHeight);
            if (prepare is not null)
                tube = prepare(quarter, tube);
            var discriminant = CircularFamilyDiscriminant(tube);
            foreach (var root in RealRoots(discriminant, -limit, limit))
            {
                var uAngle = NormalizeSectionAngle(quarter * ConicSplineForm.QuarterTurn + 2 * Math.Atan((double)root));
                if (uAngle <= sweep + AngularRoundoff)
                    cuts.Add(new(uAngle, true));
            }
        }
    }

    private static decimal[] CircularFamilyDiscriminant(decimal[][] tube)
    {
        if (tube.Length <= 2)
            return [1];
        if (tube.Length == 3)
            return Sum(Product(tube[1], tube[1]), Scale(Product(tube[0], tube[2]), -4));
        if (tube.Length == 4)
        {
            var (a, b, c, d) = (tube[3], tube[2], tube[1], tube[0]);
            return Sum(Product(Product(b, b), Product(c, c)), Scale(Product(a, Product(c, Product(c, c))), -4),
                Scale(Product(d, Product(b, Product(b, b))), -4), Scale(Product(Product(a, a), Product(d, d)), -27),
                Scale(Product(Product(a, b), Product(c, d)), 18));
        }
        // The binary discriminant also detects repeated roots at infinity.
        var e = tube[0];
        var j = tube[1];
        var k = tube[2];
        var l = tube[3];
        var m = tube[4];
        var invariant = Sum(Scale(Product(m, e), 12), Scale(Product(l, j), -3), Product(k, k));
        var cubic = Sum(Scale(Product(Product(m, k), e), 72), Scale(Product(Product(l, k), j), 9),
            Scale(Product(m, Product(j, j)), -27), Scale(Product(e, Product(l, l)), -27),
            Scale(Product(k, Product(k, k)), -2));
        return Sum(Scale(Product(invariant, Product(invariant, invariant)), 4), Scale(Product(cubic, cubic), -1));
    }

    private static decimal[][] TubePolynomial(Vector3d center, Vector3d vertical, Vector3d east, Vector3d north,
        double major, double minor, double cosineHeight)
    {
        var coefficients = new decimal[5][];
        for (var i = 0; i < coefficients.Length; i++)
            coefficients[i] = new decimal[5];
        var big = (decimal)major;
        var small = (decimal)minor;
        Add(center.X, vertical.X, east.X, north.X, 0, 1);
        Add(center.Y, vertical.Y, east.Y, north.Y, 0, 1);
        Add(center.Z, vertical.Z, east.Z, north.Z, cosineHeight, -1);
        var magnitude = coefficients.SelectMany(row => row).Max(Math.Abs);
        if (magnitude > 0)
            foreach (var row in coefficients)
                for (var i = 0; i < row.Length; i++)
                    row[i] /= magnitude;
        return coefficients;

        void Add(double centerAxis, double verticalAxis, double eastAxis, double northAxis, double cosineOffset, int sign)
        {
            var c = (decimal)centerAxis;
            var h = (decimal)cosineOffset;
            var w = 2 * small * (decimal)verticalAxis;
            var x = (decimal)eastAxis;
            var y = (decimal)northAxis;
            var inner = big - small;
            var outer = big + small;
            // Clear the sweep and tube half-angle denominators in
            // center + (major + minor cos v) radial(u) + minor sin v axis.
            decimal[][] numerator =
            [
                [(c + h) + outer * x, 2 * outer * y, (c + h) - outer * x],
                [w, 0, w],
                [(c - h) + inner * x, 2 * inner * y, (c - h) - inner * x],
            ];
            for (var i = 0; i < numerator.Length; i++)
            for (var j = i; j < numerator.Length; j++)
            {
                var term = Product(numerator[i], numerator[j]);
                var twice = i == j ? sign : 2 * sign;
                for (var k = 0; k < term.Length; k++)
                    coefficients[i + j][k] += twice * term[k];
            }
        }
    }

    private static decimal[] Product(decimal[] first, decimal[] second)
    {
        var result = new decimal[first.Length + second.Length - 1];
        for (var i = 0; i < first.Length; i++)
        for (var j = 0; j < second.Length; j++)
            result[i + j] += first[i] * second[j];
        return result;
    }

    private static decimal[] Scale(decimal[] polynomial, int factor) => Array.ConvertAll(polynomial, c => c * factor);

    private static decimal[] Sum(params decimal[][] terms)
    {
        var result = new decimal[terms.Max(term => term.Length)];
        foreach (var term in terms)
            for (var i = 0; i < term.Length; i++)
                result[i] += term[i];
        return result;
    }

    private static List<decimal> RealRoots(decimal[] coefficients, decimal min, decimal max)
    {
        // Retain decimal precision through the cancellation in the
        // discriminant and the isolation of its repeated roots.
        var degree = coefficients.Length - 1;
        while (degree > 0 && coefficients[degree] == 0)
            degree--;
        var roots = new List<decimal>();
        if (degree == 0)
            return roots;
        var magnitude = coefficients.Take(degree + 1).Max(Math.Abs);
        for (var i = 0; i <= degree; i++)
            coefficients[i] /= magnitude;
        var derivative = new decimal[degree];
        for (var i = 0; i < degree; i++)
            derivative[i] = (i + 1) * coefficients[i + 1];
        var limits = RealRoots(derivative, min, max);
        limits.Add(max);
        var a = min;
        var fa = Evaluate(a);
        if (IsZero(a, fa))
            roots.Add(a);
        foreach (var b in limits)
        {
            var fb = Evaluate(b);
            if (IsZero(b, fb))
            {
                if (b > a)
                    roots.Add(b);
            }
            else if (!IsZero(a, fa) && Math.Sign(fa) != Math.Sign(fb))
                roots.Add(Bisect(a, b, fa, fb));
            (a, fa) = (b, fb);
        }
        return roots;

        decimal Evaluate(decimal t)
        {
            var value = coefficients[degree];
            for (var i = degree - 1; i >= 0; i--)
                value = value * t + coefficients[i];
            return value;
        }

        bool IsZero(decimal t, decimal value)
        {
            var bound = Math.Abs(coefficients[degree]);
            for (var i = degree - 1; i >= 0; i--)
                bound = bound * Math.Abs(t) + Math.Abs(coefficients[i]);
            return Math.Abs(value) <= 0.00000000000000000000000001m * bound;
        }

        decimal Bisect(decimal lo, decimal hi, decimal fl, decimal fh)
        {
            while (true)
            {
                var t = lo + (hi - lo) / 2;
                if (!(lo < t && t < hi))
                    return Math.Abs(fl) <= Math.Abs(fh) ? lo : hi;
                var value = Evaluate(t);
                if (value == 0)
                    return t;
                if (Math.Sign(fl) == Math.Sign(value))
                    (lo, fl) = (t, value);
                else
                    (hi, fh) = (t, value);
            }
        }
    }
}
