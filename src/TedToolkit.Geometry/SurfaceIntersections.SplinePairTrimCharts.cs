namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private static BSplineCurve MapTrim(BSplineCurve curve, SplineChartMap source, SplineChartMap target)
        {
            if (source.IsAffine && target.IsAffine)
            {
                var controls = new Point3d[curve.ControlPoints.Length];
                for (var i = 0; i < controls.Length; i++)
                {
                    var point = curve.ControlPoints[i];
                    var mapped = target.ToInput(source.ToUnit(new Point2d(point.X, point.Y)));
                    controls[i] = new(mapped.X, mapped.Y, 0);
                }
                return BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
            }

            var degree = checked(2 * curve.Degree);
            var points = new List<Point3d>();
            var weights = new List<double>();
            var knots = new List<double>();
            var subdivisions = 0;
            foreach (var span in SplitAtKnots(curve.Knots, new(curve.DomainStart, curve.DomainEnd)))
                Append(curve.Extract(span), 0);
            return BSplineCurve.FromControlNet(degree, points.ToArray(), knots.ToArray(), weights.ToArray());

            void Append(BSplineCurve piece, int depth)
            {
                var numeratorU = new double[piece.ControlPoints.Length];
                var denominatorU = new double[numeratorU.Length];
                var numeratorV = new double[numeratorU.Length];
                var denominatorV = new double[numeratorU.Length];
                var scale = piece.Weights.IsEmpty ? 1 : piece.Weights.ToArray().Max();
                for (var i = 0; i < numeratorU.Length; i++)
                {
                    var p = piece.ControlPoints[i];
                    var w = piece.Weights.IsEmpty ? 1 : piece.Weights[i] / scale;
                    var u = ReadCoordinate(p.X, w, source.Domain.U).Warp(source.WarpU);
                    var v = ReadCoordinate(p.Y, w, source.Domain.V).Warp(source.WarpV);
                    (u, v) = Orient(u, v, source);
                    // The inverse applies reversals before the axis swap.
                    if (target.ReverseU)
                        u = u.Reverse();
                    if (target.ReverseV)
                        v = v.Reverse();
                    if (target.Swap)
                        (u, v) = (v, u);
                    u = u.Warp(1 / target.WarpU);
                    v = v.Warp(1 / target.WarpV);
                    numeratorU[i] = u.Numerator;
                    denominatorU[i] = u.Weight;
                    numeratorV[i] = v.Numerator;
                    denominatorV[i] = v.Weight;
                }

                // Positive Bernstein denominator controls give a positive-weight spline.
                // A trim may stay inside its chart even when a control extends outside it.
                if (!denominatorU.All(IsPositive) || !denominatorV.All(IsPositive))
                {
                    var middle = double.Lerp(piece.DomainStart, piece.DomainEnd, .5);
                    if (depth == 20 || subdivisions++ == 4096 || !(piece.DomainStart < middle && middle < piece.DomainEnd) ||
                        !IsPositive(denominatorU[0]) || !IsPositive(denominatorU[^1]) ||
                        !IsPositive(denominatorV[0]) || !IsPositive(denominatorV[^1]))
                        throw new ArithmeticException("The trim cannot be certified inside the projective chart.");
                    Append(piece.Extract(new(piece.DomainStart, middle)), depth + 1);
                    Append(piece.Extract(new(middle, piece.DomainEnd)), depth + 1);
                    return;
                }

                Rescale(numeratorU, denominatorU);
                Rescale(numeratorV, denominatorV);
                var mappedU = BernsteinPolynomial.Multiply(numeratorU, denominatorV);
                var mappedV = BernsteinPolynomial.Multiply(numeratorV, denominatorU);
                var mappedW = BernsteinPolynomial.Multiply(denominatorU, denominatorV);
                var share = points.Count != 0 && !curve.HasPointQueryBreak(piece.DomainStart);
                if (points.Count == 0)
                    knots.AddRange(Enumerable.Repeat(piece.DomainStart, degree + 1));
                if (share)
                    knots.RemoveAt(knots.Count - 1);
                var weightScale = share ? weights[^1] / mappedW[0] : 1;
                for (var i = share ? 1 : 0; i <= degree; i++)
                {
                    var weight = weightScale * mappedW[i];
                    var u = target.Domain.U.Evaluate(mappedU[i] / mappedW[i]);
                    var v = target.Domain.V.Evaluate(mappedV[i] / mappedW[i]);
                    if (!(weight > 0 && double.IsFinite(weight) && double.IsFinite(u) && double.IsFinite(v)))
                        throw new ArithmeticException("The mapped trim exceeds the finite spline control range.");
                    points.Add(new(u, v, 0));
                    weights.Add(weight);
                }
                knots.AddRange(Enumerable.Repeat(piece.DomainEnd, degree + 1));
            }
        }

        private static (ProjectiveTrimCoordinate U, ProjectiveTrimCoordinate V) Orient(ProjectiveTrimCoordinate u,
            ProjectiveTrimCoordinate v, SplineChartMap chart)
        {
            if (chart.Swap)
                (u, v) = (v, u);
            return (chart.ReverseU ? u.Reverse() : u, chart.ReverseV ? v.Reverse() : v);
        }

        private static ProjectiveTrimCoordinate ReadCoordinate(double value, double weight, ParameterInterval domain) =>
            new(weight * ((value - domain.Min) / domain.Length), weight);

        private static bool IsPositive(double value) => value > 0 && double.IsFinite(value);

        private static void Rescale(double[] numerators, double[] denominators)
        {
            var scale = denominators.Max();
            for (var i = 0; i < denominators.Length; i++)
            {
                numerators[i] /= scale;
                denominators[i] /= scale;
            }
        }

        private readonly record struct ProjectiveTrimCoordinate(double Numerator, double Weight)
        {
            internal ProjectiveTrimCoordinate Reverse() => new(Weight - Numerator, Weight);

            internal ProjectiveTrimCoordinate Warp(double factor) => factor == 1 ? this :
                new(factor * Numerator, (Weight - Numerator) + factor * Numerator);
        }
    }
}
