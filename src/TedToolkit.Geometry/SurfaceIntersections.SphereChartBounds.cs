// Encloses both parameter-curve lifts as in SolidCore's surface/surface/exact_pieces.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SphereSectionChart
    {
        private double BoundSphereLift(BSplineCurve arc, SphereCell cell, Point2d[] trim) =>
            BoundRadialResidual(ComposeQuadraticPatchLift(Form.Spline, cell.FirstU, cell.FirstV, cell.Patch, trim, _frame.Origin),
                arc.ControlPoints.ToArray(), arc.Weights.ToArray(), _frame.Origin);
    }

    private static RadialLift ComposeQuadraticPatchLift(BSplineSurface surface, int firstU, int firstV,
        Bounds2d patch, Point2d[] trim, Point3d origin, double[]? trimWeights = null)
    {
        var u = QuadraticBasis(Array.ConvertAll(trim, point => NormalizePatchCoordinate(point.X, patch.U)), trimWeights);
        var v = QuadraticBasis(Array.ConvertAll(trim, point => NormalizePatchCoordinate(point.Y, patch.V)), trimWeights);
        var count = 4 * (trim.Length - 1) + 1;
        var sw = new Interval[count];
        var sx = new Interval[count];
        var sy = new Interval[count];
        var sz = new Interval[count];
        for (var i = 0; i <= 2; i++)
        for (var j = 0; j <= 2; j++)
        {
            var coefficients = RoundedBernstein.Product(u[i], v[j]);
            var index = (firstU + i) * surface.ControlPointCountV + firstV + j;
            var point = surface.ControlPoints[index];
            var weight = surface.Weights[index];
            for (var k = 0; k < count; k++)
            {
                var weighted = coefficients[k] * weight;
                sw[k] += weighted;
                sx[k] += weighted * ((Interval)point.X - origin.X);
                sy[k] += weighted * ((Interval)point.Y - origin.Y);
                sz[k] += weighted * ((Interval)point.Z - origin.Z);
            }
        }
        return new(sx, sy, sz, sw);
    }

    internal static Interval NormalizePatchCoordinate(double coordinate, ParameterInterval domain) =>
        ((Interval)coordinate - domain.Min) / ((Interval)domain.Max - domain.Min);

    private static Interval[][] QuadraticBasis(Interval[] parameter, double[]? weights = null)
    {
        var complement = Array.ConvertAll(parameter, value => 1 - value);
        if (weights is not null)
            for (var i = 0; i < weights.Length; i++)
            {
                parameter[i] *= weights[i];
                complement[i] *= weights[i];
            }
        var middle = RoundedBernstein.Product(complement, parameter);
        for (var i = 0; i < middle.Length; i++)
            middle[i] *= 2;
        return [RoundedBernstein.Product(complement, complement), middle, RoundedBernstein.Product(parameter, parameter)];
    }

    internal static double Magnitude(Interval x, Interval y, Interval z) =>
        Math.BitIncrement(Math.Sqrt((x.Square() + y.Square() + z.Square()).High));
}
