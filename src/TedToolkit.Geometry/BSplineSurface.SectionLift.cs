using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal sealed class SectionLiftPatch
    {
        private readonly BSplineSurface _surface;
        private readonly Bounds2d _bounds;
        private readonly RoundedSplineControl[] _controls;

        internal SectionLiftPatch(BSplineSurface surface, Bounds2d bounds, int spanU, int spanV, Point3d origin)
        {
            _surface = surface;
            _bounds = bounds;
            _controls = ExtractSectionControls(surface, bounds, spanU, spanV, origin, 1);
        }

        internal (Interval[] X, Interval[] Y, Interval[] Z, Interval[] W) Compose(Point3d[] uv)
        {
            var lift = ComposeSectionControls(_controls, Array.ConvertAll(uv, point => new Point2d(point.X, point.Y)),
                _bounds, _surface.DegreeU, _surface.DegreeV);
            return (Array.ConvertAll(lift, control => control.X), Array.ConvertAll(lift, control => control.Y),
                Array.ConvertAll(lift, control => control.Z), Array.ConvertAll(lift, control => control.Weight));
        }
    }

    private static RoundedSplineControl[] ComposeSectionControls(RoundedSplineControl[] controls, Point2d[] uv, Bounds2d bounds,
        int degreeU, int degreeV, ReadOnlySpan<double> weights = default)
    {
        var u = ComposedBasis(uv, bounds.U, degreeU, true, weights);
        var v = ComposedBasis(uv, bounds.V, degreeV, false, weights);
        return ComposeLiftControls(controls, u, v);
    }

    internal static RoundedSplineControl[] ComposeLiftControls(ReadOnlySpan<RoundedSplineControl> controls, Interval[][] u,
        Interval[][] v)
    {
        var lift = new RoundedSplineControl[u[0].Length + v[0].Length - 1];
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
            {
                var basis = RoundedBernstein.Product(u[i], v[j]);
                var control = controls[i * v.Length + j];
                for (var k = 0; k < lift.Length; k++)
                    lift[k] = RoundedSplineControl.Add(lift[k], RoundedSplineControl.Scale(control, basis[k]));
            }
        return lift;
    }

    private static RoundedSplineControl[] ExtractSectionControls(BSplineSurface surface, Bounds2d bounds, int spanU, int spanV,
        Point3d origin, double scale, bool normalizeWeights = true)
    {
        var countU = surface.DegreeU + 1;
        var firstU = spanU - surface.DegreeU;
        var firstV = spanV - surface.DegreeV;
        var countV = surface.DegreeV + 1;
        var controls = new RoundedSplineControl[countU * countV];
        var scaleW = 1d;
        if (normalizeWeights && surface._weights.Length != 0)
        {
            scaleW = 0;
            for (var i = 0; i < countU; i++)
                for (var j = 0; j < countV; j++)
                    scaleW = Math.Max(scaleW, surface._weights[(firstU + i) * surface._countV + firstV + j]);
        }
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
            {
                var index = (firstU + i) * surface._countV + firstV + j;
                var point = surface._controlPoints[index];
                Interval weight = surface._weights.Length == 0 ? (Interval)1 : (Interval)surface._weights[index] / scaleW;
                controls[i * countV + j] = new(((Interval)point.X - origin.X) / scale * weight,
                    ((Interval)point.Y - origin.Y) / scale * weight,
                    ((Interval)point.Z - origin.Z) / scale * weight, weight);
            }
        controls = ExtractAxis(controls, countU, countV, firstU, surface._knotsU,
            bounds.U.Min, bounds.U.Max, alongU: true);
        return ExtractAxis(controls, countU, countV, firstV, surface._knotsV,
            bounds.V.Min, bounds.V.Max, alongU: false);
    }

    private static Interval[][] ComposedBasis(Point2d[] uv, ParameterInterval cell, int degree, bool alongU, ReadOnlySpan<double> weights)
    {
        var parameter = Array.ConvertAll(uv, point => SurfaceIntersections.NormalizePatchCoordinate(alongU ? point.X : point.Y, cell));
        var complement = Array.ConvertAll(parameter, value => 1 - value);
        for (var i = 0; i < weights.Length; i++)
        {
            parameter[i] *= weights[i];
            complement[i] *= weights[i];
        }
        return RoundedBernstein.ComposeBasis(parameter, complement, degree);
    }
}
