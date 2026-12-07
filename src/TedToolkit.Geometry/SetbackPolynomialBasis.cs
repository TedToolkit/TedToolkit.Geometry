// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts monomials, along_line and over_patch in SolidCore's blend/blend_setback.rs.

using static TedToolkit.Geometry.BernsteinPolynomial;

namespace TedToolkit.Geometry;

internal static class SetbackPolynomialBasis
{
    internal static (int X, int Y)[] ReadMonomials(int degree)
    {
        var terms = new (int X, int Y)[(degree + 1) * (degree + 2) / 2];
        var j = 0;
        for (var total = 0; total <= degree; total++)
        for (var x = total; x >= 0; x--)
            terms[j++] = (x, total - x);
        return terms;
    }

    internal static double[] AlongLine(int xPower, int yPower, ReadOnlySpan<double> x, ReadOnlySpan<double> y, int degree)
    {
        double[] polynomial = [1];
        for (var i = 0; i < xPower; i++)
            polynomial = Multiply(polynomial, x);
        for (var i = 0; i < yPower; i++)
            polynomial = Multiply(polynomial, y);
        return Elevate(polynomial, degree);
    }

    internal static BernsteinTensor OverPatch(int xPower, int yPower, BernsteinTensor x, BernsteinTensor y, int degree)
    {
        var polynomial = BernsteinTensor.Constant(1);
        for (var i = 0; i < xPower; i++)
            polynomial = MultiplyBilinear(polynomial, x);
        for (var i = 0; i < yPower; i++)
            polynomial = MultiplyBilinear(polynomial, y);
        return new(degree, degree, polynomial.CopyElevated(degree, degree));
    }

    private static BernsteinTensor MultiplyBilinear(BernsteinTensor a, BernsteinTensor b)
    {
        var u = a.DegreeU + 1;
        var v = a.DegreeV + 1;
        var result = new double[(u + 1) * (v + 1)];
        for (var i = 0; i < u; i++)
        for (var j = 0; j < v; j++)
        for (var k = 0; k < 2; k++)
        for (var l = 0; l < 2; l++)
        {
            var factor = (double)RoundedBernstein.Binomial(a.DegreeU, i) / RoundedBernstein.Binomial(u, i + k) *
                RoundedBernstein.Binomial(a.DegreeV, j) / RoundedBernstein.Binomial(v, j + l);
            result[(i + k) * (v + 1) + j + l] += factor * a[i, j] * b[k, l];
        }
        return new(u, v, result);
    }
}
