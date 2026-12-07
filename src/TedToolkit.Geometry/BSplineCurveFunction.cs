// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CurveFunction's evaluation and sided derivatives in SolidCore's nurbs/funcs_basic.rs.

namespace TedToolkit.Geometry;

/// <summary>An immutable scalar B-spline function of one parameter.</summary>
public sealed partial class BSplineCurveFunction
{
    private readonly double[] _coefficients;
    private readonly double[] _knots;

    /// <summary>Creates a scalar spline from its coefficients and expanded knots.</summary>
    /// <param name="degree">The nonnegative degree.</param>
    /// <param name="coefficients">One finite coefficient per basis function.</param>
    /// <param name="knots">The finite expanded knots. Unclamped ends and full-multiplicity breaks are allowed.</param>
    /// <exception cref="ArgumentException">The degree, knots or coefficient count is invalid, or a number is nonfinite.</exception>
    public BSplineCurveFunction(int degree, ReadOnlySpan<double> coefficients, ReadOnlySpan<double> knots)
    {
        var count = SplineKnots.ValidateExpandedKnots(knots, degree, nameof(knots), requireClamped: false);
        SplineBasis.ValidateFunctionCoefficients(coefficients, count);
        _coefficients = coefficients.ToArray();
        _knots = knots.ToArray();
        Degree = degree;
    }

    /// <summary>Gets the polynomial degree.</summary>
    public int Degree { get; }

    /// <summary>Gets the coefficients in knot order.</summary>
    public ReadOnlySpan<double> Coefficients => _coefficients;

    /// <summary>Gets the expanded knot vector.</summary>
    public ReadOnlySpan<double> Knots => _knots;

    /// <summary>Gets the complete knot interval, including any unclamped continuation spans.</summary>
    public ParameterInterval Domain => new(_knots[0], _knots[^1]);

    /// <summary>Evaluates the function at a parameter in the complete knot interval.</summary>
    /// <param name="parameter">The finite parameter in the function domain.</param>
    /// <param name="side">The limit to use at an interior knot.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The result exceeds double precision's finite range.</exception>
    public double Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) => EvaluateDerivatives(parameter, [], side);

    /// <summary>Evaluates the function and writes derivatives starting with order one.</summary>
    /// <param name="parameter">The finite parameter in the function domain.</param>
    /// <param name="derivatives">The destination for consecutive derivative orders. Orders above the degree are zero.</param>
    /// <param name="side">The limit to use at an interior knot.</param>
    /// <returns>The value of the function at the parameter.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">A requested value exceeds the finite range or evaluation requires too much workspace.</exception>
    public double EvaluateDerivatives(double parameter, Span<double> derivatives, SplineKnotSide side = SplineKnotSide.Right)
    {
        var span = SplineBasis.FindFunctionSpan(_knots, Degree, parameter, side, nameof(parameter));
        var width = Degree + 1;
        var order = Math.Min(Degree, derivatives.Length);
        var length = (order + 1L) * width;
        if (length > Array.MaxLength)
            throw new ArithmeticException("The derivative workspace exceeds the supported array size.");
        Span<ScaledNumber> basis = length <= 256 ? stackalloc ScaledNumber[(int)length] : new ScaledNumber[(int)length];
        SplineBasis.EvaluateTaylor(_knots, Degree, span, parameter, order, basis);
        var controls = _coefficients.AsSpan(span - Degree, width);
        var value = SplineBasis.ToFiniteFunctionValue(SplineBasis.EvaluateLinearCombination(controls, basis[..width]));
        var factorial = ScaledNumber.From(1);
        for (var k = 1; k <= order; k++)
        {
            factorial = factorial.Multiply(ScaledNumber.From(k));
            var coefficient = SplineBasis.EvaluateLinearCombination(controls, basis.Slice(k * width, width));
            derivatives[k - 1] = SplineBasis.ToFiniteFunctionValue(coefficient.Multiply(factorial));
        }
        derivatives[order..].Clear();
        return value;
    }
}
