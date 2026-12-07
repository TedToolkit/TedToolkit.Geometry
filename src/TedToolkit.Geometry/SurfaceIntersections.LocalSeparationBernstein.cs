// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts homogeneous polynomial composition and derivative bands from ssi/src/taylor.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class LocalSeparationCertificate
    {
        private static BernsteinSurfacePolynomial[] ReadNet(BSplineSurface cell, Point3d anchor)
        {
            var points = cell.ControlPoints;
            var weights = cell.Weights;
            var weightScale = weights.IsEmpty ? 1d : 0d;
            foreach (var weight in weights)
                weightScale = Math.Max(weightScale, weight);
            double[][] coefficients = [new double[points.Length], new double[points.Length],
                new double[points.Length], new double[points.Length]];
            for (var i = 0; i < points.Length; i++)
            {
                var w = weights.IsEmpty ? 1 : weights[i] / weightScale;
                var relative = points[i].OffsetFrom(anchor).Scale(w);
                if (!(w > 0) || !relative.IsFinite)
                    throw new ArithmeticException("The homogeneous cell cannot be represented.");
                coefficients[0][i] = relative.X;
                coefficients[1][i] = relative.Y;
                coefficients[2][i] = relative.Z;
                coefficients[3][i] = w;
            }
            return Array.ConvertAll(coefficients, c => new BernsteinSurfacePolynomial(cell.DegreeU, cell.DegreeV, c.AsSpan()));
        }

        private static BernsteinSurfacePolynomial[] Restrict(BernsteinSurfacePolynomial[] net, Bounds2d window) =>
            Array.ConvertAll(net, component => component.RestrictContinued(window));

        private static BernsteinSurfacePolynomial[] Compose(BernsteinSurfacePolynomial[] net,
            BernsteinSurfacePolynomial u, BernsteinSurfacePolynomial v)
        {
            var basisU = ComposeBasis(u, net[0].DegreeU);
            var basisV = ComposeBasis(v, net[0].DegreeV);
            var du = basisU[0].DegreeU + basisV[0].DegreeU;
            var dv = basisU[0].DegreeV + basisV[0].DegreeV;
            var count = (du + 1) * (dv + 1);
            double[][] coordinates = [new double[count], new double[count], new double[count], new double[count]];
            var control = 0;
            foreach (var first in basisU)
            foreach (var second in basisV)
            {
                var weights = first.Multiply(second).Coefficients;
                for (var k = 0; k < coordinates.Length; k++)
                {
                    var scale = net[k].Coefficients[control];
                    for (var i = 0; i < weights.Length; i++)
                        coordinates[k][i] += weights[i] * scale;
                }
                control++;
            }
            foreach (var coordinate in coordinates)
                foreach (var value in coordinate)
                    if (!double.IsFinite(value))
                        throw new ArithmeticException("A composed coordinate exceeded double precision.");
            return Array.ConvertAll(coordinates, c => new BernsteinSurfacePolynomial(du, dv, c.AsSpan()));
        }

        private static BernsteinSurfacePolynomial[] ComposeBasis(BernsteinSurfacePolynomial parameter, int degree)
        {
            var one = BernsteinSurfacePolynomial.Constant(1);
            var complement = one.Subtract(parameter);
            BernsteinSurfacePolynomial[] basis = [one];
            for (var order = 1; order <= degree; order++)
            {
                var next = new BernsteinSurfacePolynomial[order + 1];
                next[0] = basis[0].Multiply(complement);
                for (var i = 1; i < order; i++)
                    next[i] = basis[i - 1].Multiply(parameter).Add(basis[i].Multiply(complement));
                next[order] = basis[^1].Multiply(parameter);
                basis = next;
            }
            return basis;
        }

        private static bool TryDerivativeBands(BernsteinSurfacePolynomial[] b,
            Bounds2d reach, BernsteinSurfacePolynomial[] numerator, BernsteinSurfacePolynomial denominator,
            SplineSeparationSeries series, Bounds2d window, double inverseNorm, double radius, double rounding,
            out double gradient, out double hessian)
        {
            (gradient, hessian) = (0, 0);
            if (!TryQuotientDerivativeBounds(numerator, denominator, window.Width, window.Height, out var g) ||
                !TryExactDerivativeBounds(b, reach.Width, reach.Height, out var m))
                return false;
            var g1 = LargestAtOrder(g, 1) + rounding;
            var g2 = LargestAtOrder(g, 2) + rounding;
            var m2 = LargestAtOrder(m, 2);
            var m3 = LargestAtOrder(m, 3);
            var lip = m[Index(2, 0)] + 2 * m[Index(1, 1)] + m[Index(0, 2)];
            BernsteinSurfacePolynomial[] approximation = [series.SecondU, series.SecondV, series.Distance];
            var p1 = Math.Max(Bound(approximation, 1, 0, window.Width, window.Height),
                Bound(approximation, 0, 1, window.Width, window.Height));
            var p2 = Math.Max(Bound(approximation, 2, 0, window.Width, window.Height), Math.Max(
                Bound(approximation, 1, 1, window.Width, window.Height), Bound(approximation, 0, 2, window.Width, window.Height)));
            // Differentiate the implicit equation once and twice, with the same inverse-Jacobian bound.
            gradient = inverseNorm * (g1 + lip * radius * p1);
            hessian = inverseNorm * (g2 + lip * radius * p2 + 8 * m3 * radius * p1 * p1 +
                4 * m2 * gradient * (2 * p1 + gradient));
            return double.IsFinite(gradient) && double.IsFinite(hessian);
        }

        private static bool TryQuotientDerivativeBounds(BernsteinSurfacePolynomial[] numerators, BernsteinSurfacePolynomial w,
            double width, double height, out double[] bounds)
        {
            const int order = 2;
            bounds = new double[Index(order + 1, 0)];
            var floor = w.CoefficientBounds.Minimum;
            if (!(floor > 0))
                return false;
            var wBounds = new double[bounds.Length];
            for (var degree = 0; degree <= order; degree++)
            for (var i = 0; i <= degree; i++)
            {
                var j = degree - i;
                var index = Index(i, j);
                var widthPower = Math.Pow(width, i) * Math.Pow(height, j);
                wBounds[index] = Partial(w, i, j).MaximumAbsoluteCoefficient / widthPower;
                var sum = Bound(numerators, i, j, width, height);
                // Apply Leibniz to w * quotient, moving lower derivatives to the numerator bound.
                for (var u = 0; u <= i; u++)
                for (var v = u == 0 ? 1 : 0; v <= j; v++)
                    sum += RoundedBernstein.Binomial(i, u) * RoundedBernstein.Binomial(j, v) *
                        wBounds[Index(u, v)] * bounds[Index(i - u, j - v)];
                bounds[index] = sum / floor;
                if (!double.IsFinite(bounds[index]))
                    return false;
            }
            return true;
        }

        private static bool TryExactDerivativeBounds(BernsteinSurfacePolynomial[] net, double width, double height,
            out double[] bounds)
        {
            const int order = 3;
            bounds = new double[Index(order + 1, 0)];
            var w = net[3];
            var floor = w.CoefficientBounds.Minimum;
            if (!(floor > 0))
                return false;
            var wu = w.Differentiate(SurfaceParameterAxis.U);
            var wv = w.Differentiate(SurfaceParameterAxis.V);
            var numerators = new BernsteinSurfacePolynomial[bounds.Length][];
            numerators[0] = net[..3];
            for (var degree = 0; degree <= order; degree++)
            for (var i = 0; i <= degree; i++)
            {
                var j = degree - i;
                var index = Index(i, j);
                if (degree > 0)
                {
                    var alongU = i > 0;
                    var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
                    var previous = alongU ? Index(i - 1, j) : Index(i, j - 1);
                    var dw = alongU ? wu : wv;
                    // Keep the exact numerator so weight and numerator variations cancel before taking absolute bounds.
                    numerators[index] = Array.ConvertAll(numerators[previous],
                        p => p.Differentiate(axis).Multiply(w).AddScaled(p.Multiply(dw), -degree));
                }
                var scale = Math.Pow(floor, degree + 1) * Math.Pow(width, i) * Math.Pow(height, j);
                bounds[index] = numerators[index].Max(static p => p.MaximumAbsoluteCoefficient) / scale;
                if (!double.IsFinite(bounds[index]))
                    return false;
            }
            return true;
        }

        private static double LargestAtOrder(double[] bounds, int degree)
        {
            var maximum = 0d;
            for (var i = 0; i <= degree; i++)
                maximum = Math.Max(maximum, bounds[Index(i, degree - i)]);
            return maximum;
        }

        private static double Bound(BernsteinSurfacePolynomial[] polynomials, int u, int v, double width, double height)
        {
            var maximum = 0d;
            foreach (var polynomial in polynomials)
                maximum = Math.Max(maximum, Partial(polynomial, u, v).MaximumAbsoluteCoefficient);
            return maximum / (Math.Pow(width, u) * Math.Pow(height, v));
        }

        private static BernsteinSurfacePolynomial Partial(BernsteinSurfacePolynomial polynomial, int u, int v)
        {
            for (var i = 0; i < u; i++)
                polynomial = polynomial.Differentiate(SurfaceParameterAxis.U);
            for (var i = 0; i < v; i++)
                polynomial = polynomial.Differentiate(SurfaceParameterAxis.V);
            return polynomial;
        }
    }
}
