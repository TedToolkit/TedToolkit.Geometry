// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the fixed lines, diagonal restriction and boundary division in ssi/src/field.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BernsteinSurfacePolynomial
{
    /// <summary>Gets the univariate Bernstein coefficients on a fixed U or V line in the unit square.</summary>
    /// <param name="fixedAxis">The parameter held fixed.</param>
    /// <param name="parameter">The fixed value in the unit interval.</param>
    /// <returns>The coefficients along the other axis, in increasing parameter order.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An argument is outside its supported range.</exception>
    public double[] GetIsoparametricCoefficients(SurfaceParameterAxis fixedAxis, double parameter)
    {
        ValidateParameter(parameter, nameof(parameter));
        var alongU = ReadAxis(fixedAxis);
        var degree = alongU ? DegreeU : DegreeV;
        var count = (alongU ? DegreeV : DegreeU) + 1;
        var result = new double[count];
        Span<double> work = stackalloc double[degree + 1];
        for (var i = 0; i < count; i++)
        {
            if (parameter == 0 || parameter == 1)
            {
                var at = parameter == 0 ? 0 : degree;
                result[i] = alongU ? this[at, i] : this[i, at];
                continue;
            }
            for (var j = 0; j <= degree; j++)
                work[j] = alongU ? this[j, i] : this[i, j];
            result[i] = EvaluateLine(work, parameter);
        }
        return result;
    }

    /// <summary>Gets the univariate Bernstein coefficients on a directed segment in the unit square.</summary>
    /// <param name="start">The segment point at parameter zero.</param>
    /// <param name="end">The segment point at parameter one.</param>
    /// <returns>The coefficients of degree equal to the sum of the tensor degrees.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An endpoint is outside the unit square.</exception>
    /// <exception cref="ArithmeticException">A coefficient exceeds the finite range.</exception>
    public double[] GetSegmentCoefficients(Point2d start, Point2d end)
    {
        ValidateParameter(start.X, nameof(start));
        ValidateParameter(start.Y, nameof(start));
        ValidateParameter(end.X, nameof(end));
        ValidateParameter(end.Y, nameof(end));
        var rectangle = Restrict(new(start.X, end.X), new(start.Y, end.Y));
        var reverseU = start.X > end.X;
        var reverseV = start.Y > end.Y;
        var result = new double[DegreeU + DegreeV + 1];
        Span<double> factors = stackalloc double[Math.Min(DegreeU, DegreeV) + 1];
        for (var k = 0; k < result.Length; k++)
        {
            var (first, count) = Bezier.WriteProductWeights(DegreeU, DegreeV, k, factors);
            var value = 0d;
            for (var i = 0; i < count; i++)
            {
                var u = first + i;
                var v = k - u;
                value += factors[i] * rectangle[reverseU ? DegreeU - u : u, reverseV ? DegreeV - v : v];
            }
            if (!double.IsFinite(value))
                throw new ArithmeticException("A segment coefficient exceeded the finite range.");
            result[k] = value;
        }
        return result;
    }

    /// <summary>Divides by the linear factor that vanishes on a selected side of the unit square.</summary>
    /// <param name="side">One boundary side.</param>
    /// <param name="zeroTolerance">The largest magnitude allowed in the discarded boundary coefficients.</param>
    /// <param name="quotient">The degree-reduced polynomial on success.</param>
    /// <returns>True when the polynomial has positive degree across the side and its boundary coefficients meet the tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The side or zero tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A quotient coefficient exceeds the finite range.</exception>
    public bool TryDivideBoundaryFactor(SurfaceBoundarySides side, double zeroTolerance,
        [NotNullWhen(true)] out BernsteinSurfacePolynomial? quotient)
    {
        if (!(zeroTolerance >= 0 && double.IsFinite(zeroTolerance)))
            throw new ArgumentOutOfRangeException(nameof(zeroTolerance));
        var (axis, low) = side switch
        {
            SurfaceBoundarySides.MinimumU => (SurfaceParameterAxis.U, true),
            SurfaceBoundarySides.MaximumU => (SurfaceParameterAxis.U, false),
            SurfaceBoundarySides.MinimumV => (SurfaceParameterAxis.V, true),
            SurfaceBoundarySides.MaximumV => (SurfaceParameterAxis.V, false),
            _ => throw new ArgumentOutOfRangeException(nameof(side)),
        };
        quotient = null;
        var u = axis == SurfaceParameterAxis.U;
        var degree = u ? DegreeU : DegreeV;
        if (degree == 0)
            return false;
        foreach (var coefficient in GetIsoparametricCoefficients(axis, low ? 0 : 1))
            if (Math.Abs(coefficient) > zeroTolerance)
                return false;

        quotient = DivideBoundaryFactor(axis, low);
        return true;
    }

    internal BernsteinSurfacePolynomial DivideBoundaryFactor(SurfaceParameterAxis axis, bool low)
    {
        var u = axis == SurfaceParameterAxis.U;
        var degree = u ? DegreeU : DegreeV;
        var rows = u ? DegreeU : DegreeU + 1;
        var columns = u ? DegreeV + 1 : DegreeV;
        var result = new double[rows * columns];
        for (var i = 0; i < rows; i++)
        for (var j = 0; j < columns; j++)
        {
            var k = u ? i : j;
            var factor = (double)degree / (low ? k + 1 : degree - k);
            var value = low ? this[u ? i + 1 : i, u ? j : j + 1] : this[i, j];
            result[i * columns + j] = value * factor;
        }
        return new(rows - 1, columns - 1, result);
    }
}
