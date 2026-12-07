// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ssi/src/taylor.rs::{Series::bernstein,separation_series}.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

// All three polynomials use the unit square of the first window. The UV polynomials return unit coordinates on the second cell.
internal sealed record SplineSeparationSeries(BernsteinSurfacePolynomial SecondU, BernsteinSurfacePolynomial SecondV,
    BernsteinSurfacePolynomial Distance);

public static partial class SurfaceIntersections
{
    internal static bool TryBuildSplineSeparationSeries(BSplineSurface first, BSplineSurface second, Bounds2d window,
        Vector3d direction, Point2d secondSeed, double distanceSeed, int order, [NotNullWhen(true)] out SplineSeparationSeries? series)
    {
        series = null;
        if (order is < 1 or > 8 || !secondSeed.IsFinite || !double.IsFinite(distanceSeed) ||
            !window.Min.IsFinite || !window.Max.IsFinite ||
            !(window.Width > 0 && window.Height > 0 && double.IsFinite(window.Width + window.Height)) ||
            !direction.TryNormalizeDirection(out var unit))
            return false;
        try
        {
            var center = window.Midpoint;
            var count = Index(order + 1, 0);
            var a = new Vector3d[count];
            var origin = ReadTaylor(first, center, window.Width, window.Height, order, a);
            if (!TryIntersectContinuedCell(second, new(origin, unit), secondSeed, distanceSeed, out var hit))
                return false;
            var domain = second.ActiveSurfaceBounds;
            var b = new Vector3d[count];
            ReadTaylor(second, hit.Parameters, domain.Width, domain.Height, order, b);
            var columnU = b[Index(1, 0)];
            var columnV = b[Index(0, 1)];
            Span<Vector3d> inverse = stackalloc Vector3d[3];
            if (!TryReadDirectionalInverse(columnU, columnV, unit, inverse))
                return false;

            var u = new double[count];
            var v = new double[count];
            var distance = new double[count];
            for (var degree = 1; degree <= order; degree++)
            {
                // Each nonlinear term of this order depends on the previously solved lower orders.
                var powersU = Powers(u, degree);
                var powersV = Powers(v, degree);
                for (var j = 0; j <= degree; j++)
                {
                    var i = degree - j;
                    var index = Index(i, j);
                    var residual = a[index];
                    for (var total = 2; total <= degree; total++)
                    for (var q = 0; q <= total; q++)
                    {
                        var p = total - q;
                        var scale = ProductTerm(powersU[p], powersV[q], i, j);
                        residual = residual.Subtract(b[Index(p, q)].Scale(scale));
                    }
                    var step = new Vector3d(inverse[0].Dot(residual), inverse[1].Dot(residual), inverse[2].Dot(residual));
                    if (!step.IsFinite)
                        return false;
                    (u[index], v[index], distance[index]) = (step.X, step.Y, step.Z);
                }
            }
            (u[0], v[0], distance[0]) = ((hit.Parameters.X - domain.Min.X) / domain.Width,
                (hit.Parameters.Y - domain.Min.Y) / domain.Height, hit.LineParameter);
            var basis = CenteredBernsteinPowers(order);
            var secondU = ToBernstein(u, basis, order);
            var secondV = ToBernstein(v, basis, order);
            var separation = ToBernstein(distance, basis, order);
            if (secondU is null || secondV is null || separation is null)
                return false;
            series = new(secondU, secondV, separation);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryReadDirectionalInverse(Vector3d u, Vector3d v, Vector3d direction, Span<Vector3d> inverse)
    {
        var minus = direction.Scale(-1);
        if (!TrySolveDirectionalColumns(u, v, minus, new(1, 0, 0), out var x) ||
            !TrySolveDirectionalColumns(u, v, minus, new(0, 1, 0), out var y) ||
            !TrySolveDirectionalColumns(u, v, minus, new(0, 0, 1), out var z))
            return false;
        inverse[0] = new(x.X, y.X, z.X);
        inverse[1] = new(x.Y, y.Y, z.Y);
        inverse[2] = new(x.Z, y.Z, z.Z);
        return true;
    }

    private static Point3d ReadTaylor(BSplineSurface cell, Point2d center, double width, double height, int order,
        Span<Vector3d> coefficients)
    {
        Span<Vector3d> partials = stackalloc Vector3d[Index(order + 1, 0) - 1];
        var position = cell.EvaluateContinuedEndSpans(center.X, center.Y, order, partials, SplineKnotSide.Right, SplineKnotSide.Right);
        var scaleU = 1d;
        var row = 0;
        for (var i = 0; i <= order; i++)
        {
            if (i > 0)
                scaleU *= width / i;
            var scale = scaleU;
            for (var j = 0; j <= order - i; j++)
            {
                if (i == 0 && j == 0)
                    continue;
                if (j > 0)
                    scale *= height / j;
                coefficients[Index(i, j)] = partials[row++].Scale(scale);
            }
        }
        return position;
    }

    private static double[][] Powers(double[] coefficients, int order)
    {
        var count = Index(order + 1, 0);
        var powers = new double[order + 1][];
        powers[0] = new double[count];
        powers[0][0] = 1;
        powers[1] = coefficients[..count];
        // The recurrence consumes only the coefficients already known from the previous order.
        Array.Clear(powers[1], Index(order, 0), order + 1);
        for (var power = 2; power <= order; power++)
        {
            var result = new double[count];
            for (var total = power; total <= order; total++)
            for (var j = 0; j <= total; j++)
                result[Index(total - j, j)] = ProductTerm(powers[power - 1], powers[1], total - j, j);
            powers[power] = result;
        }
        return powers;
    }

    private static double ProductTerm(double[] a, double[] b, int u, int v)
    {
        var total = 0d;
        for (var i = 0; i <= u; i++)
        for (var j = 0; j <= v; j++)
            total += a[Index(i, j)] * b[Index(u - i, v - j)];
        return total;
    }

    private static double[][] CenteredBernsteinPowers(int order)
    {
        var basis = new double[order + 1][];
        double[] power = [1];
        for (var i = 0; i < basis.Length; i++)
        {
            basis[i] = BernsteinPolynomial.Elevate(power, order);
            if (i < order)
                power = BernsteinPolynomial.Multiply(power, [-.5, .5]);
        }
        return basis;
    }

    private static BernsteinSurfacePolynomial? ToBernstein(double[] coefficients, double[][] basis, int order)
    {
        var controls = new double[(order + 1) * (order + 1)];
        for (var u = 0; u <= order; u++)
        for (var v = 0; v <= order; v++)
        {
            var value = 0d;
            for (var i = 0; i <= order; i++)
            for (var j = 0; j <= order - i; j++)
                value += coefficients[Index(i, j)] * basis[i][u] * basis[j][v];
            if (!double.IsFinite(value))
                return null;
            controls[u * (order + 1) + v] = value;
        }
        return new(order, order, controls.AsSpan());
    }

    private static int Index(int u, int v)
    {
        var total = u + v;
        return total * (total + 1) / 2 + v;
    }
}
