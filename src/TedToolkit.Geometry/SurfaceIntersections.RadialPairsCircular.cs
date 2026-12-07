using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class RadialPairSection
    {
        private void AddCircularSection(ParameterInterval angles, double firstHeight, double secondHeight)
        {
            var offset = UnwrappedSecondOffset(angles);
            var breaks = new List<double> { first.ToU(angles.Min) };
            var spatial = new List<Point3d>();
            var weights = new List<double>();
            var secondPoints = new List<Point3d>();
            var secondWeights = new List<double>();
            var bound = 0d;
            var sourceAngle = angles.Min;
            foreach (var endAngle in RadialChartSpanEnds(angles, _axisSign, offset))
            {
                if (endAngle - sourceAngle <= AngularRoundoff && endAngle != angles.Max)
                    continue;
                var a = breaks[^1];
                var b = first.ToU(endAngle);
                if (!(a < b))
                    continue;
                var c = secondPoints.Count == 0 ? second.ToU(SecondAngle(sourceAngle, offset)) : secondPoints[^1].X;
                var d = second.ToU(SecondAngle(endAngle, offset));
                var curve = first.Form.Spline.CreateIsoCurveAtV(firstHeight, new(a, b));
                if (curve.ControlPoints.Length != 3)
                    throw new ArithmeticException("A radial section span crosses a first-chart knot.");

                var ratio = AngularWeightRatio(a, b, c, d, _axisSign, offset);
                var w0 = secondWeights.Count == 0 ? 1 : secondWeights[^1];
                var w1 = w0 * ratio;

                var emit = curve.ControlPoints.ToArray();
                var w = curve.Weights.ToArray();
                var skip = spatial.Count == 0 ? 0 : 1;
                if (skip != 0)
                {
                    var scale = weights[^1] / w[0];
                    emit[0] = spatial[^1];
                    w[0] = weights[^1];
                    w[1] *= scale;
                    w[2] *= scale;
                }
                var firstLift = RadialHomogeneousLift(first, a, b, 1, 1, firstHeight, emit[0]);
                var secondLift = RadialHomogeneousLift(second, c, d, w0, w1, secondHeight, emit[0]);
                bound = Math.Max(bound, Math.Max(BoundRadialResidual(firstLift, emit, w, emit[0]),
                    BoundRadialResidual(secondLift, emit, w, emit[0])));
                spatial.AddRange(emit.AsSpan(skip));
                weights.AddRange(w.AsSpan(skip));
                if (skip == 0)
                {
                    secondPoints.Add(new(c, secondHeight, 0));
                    secondWeights.Add(w0);
                }
                secondPoints.Add(new(d, secondHeight, 0));
                secondWeights.Add(w1);
                breaks.Add(b);
                sourceAngle = endAngle;
            }
            if (breaks.Count < 2 || breaks[^1] != first.ToU(angles.Max))
                throw new ArithmeticException("The circular section collapses in the spline chart.");
            RequireRadialLift(bound);
            var min = breaks[0];
            var max = breaks[^1];
            var leader = new BSplineCurve(2, spatial.ToArray(), ClampedKnots(breaks, 2), weights.ToArray());
            var firstUv = new BSplineCurve(1, [new(min, firstHeight, 0), new(max, firstHeight, 0)], [min, min, max, max]);
            var secondUv = new BSplineCurve(1, secondPoints.ToArray(), ClampedKnots(breaks, 1), secondWeights.ToArray());
            _curves.Add(new(leader, firstUv, secondUv, bound, false));
        }
    }

    private static List<double> RadialChartSpanEnds(ParameterInterval angles, double sign, double offset)
    {
        var ends = new List<double> { angles.Max };
        for (var quarter = 1; quarter < 4; quarter++)
        {
            var axis = quarter * ConicSplineForm.QuarterTurn;
            AddKnot(axis);
            AddKnot(sign * (axis - offset));
        }
        ends.Sort();
        return ends;

        void AddKnot(double angle)
        {
            if (angles.Min + AngularRoundoff < angle && angle < angles.Max - AngularRoundoff)
                ends.Add(angle);
        }
    }

    private static double AngularWeightRatio(double a, double b, double c, double d, double sign, double offset)
    {
        // Within two quarter arcs, the half-angle tangent changes by a
        // fractional linear map. Its denominator gives the UV weights.
        var qa = Math.Floor(a + (b - a) / 2);
        var qb = Math.Floor(c + (d - c) / 2);
        var delta = .5 * (offset + (sign * qa - qb) * (Math.PI / 2)) + (sign - 1) * (Math.PI / 8);
        var (sine, cosine) = Math.SinCos(delta);
        var eighth = Math.Tan(Math.PI / 8);
        var lambdaA = cosine - sign * eighth * (2 * (a - qa) - 1) * sine;
        var lambdaB = cosine - sign * eighth * (2 * (b - qa) - 1) * sine;
        if (!(lambdaA > 0 && lambdaB > 0))
            throw new ArithmeticException("The radial chart map has no positive denominator.");
        return lambdaB / lambdaA;
    }

    private readonly record struct RadialLift(Interval[] X, Interval[] Y, Interval[] Z, Interval[] W);

    private static RadialLift RadialHomogeneousLift(PairChart chart, double a, double b, double wa, double wb,
        double height, Point3d origin)
    {
        var surface = chart.Form.Spline;
        var mid = a + (b - a) / 2;
        var span = SplineBasis.FindSpan(surface.KnotsU, 2, mid);
        var range = new ParameterInterval(surface.KnotsU[span], surface.KnotsU[span + 1]);
        if (Math.Min(a, b) < range.Min || Math.Max(a, b) > range.Max)
            throw new ArithmeticException("The radial lift crosses an unresolved chart knot.");
        Interval ua = NormalizePatchCoordinate(a, range);
        Interval ub = NormalizePatchCoordinate(b, range);
        Interval[] numerator = [ua * wa, ub * wb];
        Interval[] complement = [(1 - ua) * wa, (1 - ub) * wb];
        Interval[][] basis =
        [
            RoundedBernstein.Product(complement, complement),
            RoundedBernstein.Product(complement, numerator),
            RoundedBernstein.Product(numerator, numerator),
        ];
        var v = NormalizePatchCoordinate(height, chart.Heights);
        var x = new Interval[3];
        var y = new Interval[3];
        var z = new Interval[3];
        var w = new Interval[3];
        for (var i = 0; i <= 2; i++)
        {
            var index = (span - 2 + i) * surface.ControlPointCountV;
            var p = surface.ControlPoints[index];
            var q = surface.ControlPoints[index + 1];
            var firstWeight = (1 - v) * surface.Weights[index];
            var lastWeight = v * surface.Weights[index + 1];
            var hx = firstWeight * ((Interval)p.X - origin.X) + lastWeight * ((Interval)q.X - origin.X);
            var hy = firstWeight * ((Interval)p.Y - origin.Y) + lastWeight * ((Interval)q.Y - origin.Y);
            var hz = firstWeight * ((Interval)p.Z - origin.Z) + lastWeight * ((Interval)q.Z - origin.Z);
            for (var j = 0; j <= 2; j++)
            {
                var coefficient = i == 1 ? 2 * basis[i][j] : basis[i][j];
                w[j] += coefficient * (firstWeight + lastWeight);
                x[j] += coefficient * hx;
                y[j] += coefficient * hy;
                z[j] += coefficient * hz;
            }
        }
        return new(x, y, z, w);
    }

    private static double BoundRadialPoint(PairChart chart, double u, double height, Point3d point)
    {
        var lift = RadialHomogeneousLift(chart, u, u, 1, 1, height, point);
        return Magnitude(lift.X[0] / lift.W[0], lift.Y[0] / lift.W[0], lift.Z[0] / lift.W[0]);
    }

    private static double BoundRadialResidual(RadialLift lift, Point3d[] points, double[] weights, Point3d origin)
    {
        var w = Array.ConvertAll(weights, value => (Interval)value);
        var denominator = RoundedBernstein.Product(w, lift.W).Min(coefficient => coefficient.Low);
        if (!(denominator > 0))
            return double.PositiveInfinity;
        var rx = Axis(lift.X, Array.ConvertAll(points, point => (Interval)point.X - origin.X));
        var ry = Axis(lift.Y, Array.ConvertAll(points, point => (Interval)point.Y - origin.Y));
        var rz = Axis(lift.Z, Array.ConvertAll(points, point => (Interval)point.Z - origin.Z));
        return Magnitude((Interval)rx / denominator, (Interval)ry / denominator, (Interval)rz / denominator);

        double Axis(Interval[] source, Interval[] controls)
        {
            for (var i = 0; i < controls.Length; i++)
                controls[i] *= w[i];
            var left = RoundedBernstein.Product(source, w);
            var right = RoundedBernstein.Product(controls, lift.W);
            var bound = 0d;
            for (var i = 0; i < left.Length; i++)
                bound = Math.Max(bound, (left[i] - right[i]).Magnitude);
            return bound;
        }
    }
}
