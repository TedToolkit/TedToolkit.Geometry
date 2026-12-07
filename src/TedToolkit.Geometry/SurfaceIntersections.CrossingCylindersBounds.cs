using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static RadialLift ComposeRadialLift(BSplineSurface surface, ParameterInterval heights, Point3d[] uv,
        double[] weights, Point3d origin, int span)
    {
        var range = new ParameterInterval(surface.KnotsU[span], surface.KnotsU[span + 1]);
        if (uv.Any(point => !range.Contains(point.X)))
            throw new ArithmeticException("The radial lift crosses an unresolved chart knot.");
        var u = new Interval[uv.Length];
        var uComplement = new Interval[uv.Length];
        var v = new Interval[uv.Length];
        var vComplement = new Interval[uv.Length];
        var w = Array.ConvertAll(weights, value => (Interval)value);
        for (var i = 0; i < uv.Length; i++)
        {
            var ui = NormalizePatchCoordinate(uv[i].X, range);
            var vi = NormalizePatchCoordinate(uv[i].Y, heights);
            u[i] = ui * w[i];
            uComplement[i] = (1 - ui) * w[i];
            v[i] = vi * w[i];
            vComplement[i] = (1 - vi) * w[i];
        }
        Interval[][] basis =
        [
            RoundedBernstein.Product(uComplement, uComplement),
            RoundedBernstein.Product(uComplement, u),
            RoundedBernstein.Product(u, u),
        ];
        var count = 3 * (uv.Length - 1) + 1;
        var x = new Interval[count];
        var y = new Interval[count];
        var z = new Interval[count];
        var denominator = new Interval[count];
        for (var i = 0; i <= 2; i++)
        {
            var index = (span - 2 + i) * surface.ControlPointCountV;
            var lower = surface.ControlPoints[index];
            var upper = surface.ControlPoints[index + 1];
            var weight = surface.Weights[index];

            // Cylinder and cone weights are constant along each generator.
            // Compose the quadratic-by-linear patch with the cubic UV.
            var bottom = RoundedBernstein.Product(basis[i], vComplement);
            var top = RoundedBernstein.Product(basis[i], v);
            var total = RoundedBernstein.Product(basis[i], w);
            for (var j = 0; j < count; j++)
            {
                var factor = i == 1 ? 2 * (Interval)weight : (Interval)weight;
                denominator[j] += factor * total[j];
                x[j] += factor * (bottom[j] * ((Interval)lower.X - origin.X) + top[j] * ((Interval)upper.X - origin.X));
                y[j] += factor * (bottom[j] * ((Interval)lower.Y - origin.Y) + top[j] * ((Interval)upper.Y - origin.Y));
                z[j] += factor * (bottom[j] * ((Interval)lower.Z - origin.Z) + top[j] * ((Interval)upper.Z - origin.Z));
            }
        }
        return new(x, y, z, denominator);
    }
}
