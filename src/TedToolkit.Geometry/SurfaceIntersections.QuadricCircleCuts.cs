namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static List<double> CircleQuadricAngles(Vector3d center, Vector3d cosine, Vector3d sine, bool stationary = false)
    {
        // The coordinates represent (x, y, radius) in the radial chart.
        // In each quadrant the half-angle substitution clears the denominator
        // of x² + y² - radius² and gives a bounded quartic.
        var scale = Math.Max(center.MaximumMagnitude, Math.Max(cosine.MaximumMagnitude, sine.MaximumMagnitude));
        var angles = new List<double>();
        if (scale == 0)
            return angles;
        if (!double.IsFinite(scale))
            throw new ArithmeticException("A circular section boundary cannot be represented.");
        center = center.Divide(scale);
        cosine = cosine.Divide(scale);
        sine = sine.Divide(scale);
        Span<double> roots = stackalloc double[4];
        Span<double> coefficients = stackalloc double[5];
        var limit = Math.Tan(Math.PI / 8);
        for (var quarter = 0; quarter < 4; quarter++)
        {
            var (x, y) = quarter switch
            {
                0 => (cosine, sine),
                1 => (sine, cosine.Scale(-1)),
                2 => (cosine.Scale(-1), sine.Scale(-1)),
                _ => (sine.Scale(-1), cosine),
            };
            var q0 = center.Add(x);
            var q1 = y.Scale(2);
            var q2 = center.Subtract(x);
            coefficients[0] = RadialQuadricProduct(q0, q0);
            coefficients[1] = 2 * RadialQuadricProduct(q0, q1);
            coefficients[2] = RadialQuadricProduct(q1, q1) + 2 * RadialQuadricProduct(q0, q2);
            coefficients[3] = 2 * RadialQuadricProduct(q1, q2);
            coefficients[4] = RadialQuadricProduct(q2, q2);
            if (stationary)
            {
                // Differentiate the rational polynomial before clearing its
                // half-angle denominator. The terms of degree five cancel.
                var (a, b, c, d, e) = (coefficients[0], coefficients[1], coefficients[2], coefficients[3], coefficients[4]);
                coefficients[0] = b;
                coefficients[1] = 2 * c - 4 * a;
                coefficients[2] = 3 * (d - b);
                coefficients[3] = 4 * e - 2 * c;
                coefficients[4] = -d;
            }
            var count = PolynomialRoots.IsolateBounded(coefficients, -limit, limit, roots);
            foreach (var root in roots[..count])
                angles.Add(quarter * ConicSplineForm.QuarterTurn + 2 * Math.Atan(root));
        }
        return angles;
    }

    private static double RadialQuadricProduct(Vector3d a, Vector3d b) =>
        Math.FusedMultiplyAdd(a.X, b.X, Math.FusedMultiplyAdd(a.Y, b.Y, -a.Z * b.Z));

    private static List<double> TorusCircleAngles(Vector3d center, Vector3d x, Vector3d y, double major, double minor,
        bool stationary = false)
    {
        // Squared distance from the torus origin is harmonic along a circle.
        var twiceMajor = 2 * major;
        var radiusDifference = (major - minor) * (major + minor);
        var p = new Vector3d(twiceMajor * center.X, twiceMajor * center.Y,
            center.LengthSquared + x.LengthSquared + radiusDifference);
        var u = new Vector3d(twiceMajor * x.X, twiceMajor * x.Y, 2 * center.Dot(x));
        var v = new Vector3d(twiceMajor * y.X, twiceMajor * y.Y, 2 * center.Dot(y));
        return CircleQuadricAngles(p, u, v, stationary);
    }
}
