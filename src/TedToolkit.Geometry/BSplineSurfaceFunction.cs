// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SurfaceFunction::eval in SolidCore's nurbs/funcs_basic.rs.

namespace TedToolkit.Geometry;

/// <summary>An immutable scalar tensor-product B-spline function of two parameters.</summary>
public sealed class BSplineSurfaceFunction
{
    private readonly double[] _coefficients;
    private readonly double[] _knotsU;
    private readonly double[] _knotsV;

    /// <summary>Creates a scalar spline function from its coefficient grid and expanded knots.</summary>
    /// <param name="degreeU">The nonnegative degree in U.</param>
    /// <param name="degreeV">The nonnegative degree in V.</param>
    /// <param name="coefficients">One finite coefficient per basis pair, with V varying fastest.</param>
    /// <param name="knotsU">The finite expanded U knots.</param>
    /// <param name="knotsV">The finite expanded V knots.</param>
    /// <exception cref="ArgumentException">The degrees, knots or coefficient count are invalid, or a number is nonfinite.</exception>
    public BSplineSurfaceFunction(int degreeU, int degreeV, ReadOnlySpan<double> coefficients,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV)
    {
        CoefficientCountU = SplineKnots.ValidateExpandedKnots(knotsU, degreeU, nameof(knotsU), requireClamped: false);
        CoefficientCountV = SplineKnots.ValidateExpandedKnots(knotsV, degreeV, nameof(knotsV), requireClamped: false);
        SplineBasis.ValidateFunctionCoefficients(coefficients, (long)CoefficientCountU * CoefficientCountV);
        _coefficients = coefficients.ToArray();
        _knotsU = knotsU.ToArray();
        _knotsV = knotsV.ToArray();
        DegreeU = degreeU;
        DegreeV = degreeV;
    }

    /// <summary>Interpolates scalar samples on a rectangular grid of parameter sites.</summary>
    /// <param name="samples">Finite scalar values with V varying fastest.</param>
    /// <param name="parametersU">Finite strictly increasing U sample sites.</param>
    /// <param name="parametersV">Finite strictly increasing V sample sites.</param>
    /// <param name="degreeU">The positive degree in U, less than the number of U sites.</param>
    /// <param name="degreeV">The positive degree in V, less than the number of V sites.</param>
    /// <returns>The scalar spline interpolant on the supplied parameter rectangle.</returns>
    /// <exception cref="ArgumentException">The sample grid, degrees, or sites are invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolating coefficients cannot be solved.</exception>
    public static BSplineSurfaceFunction InterpolateGrid(ReadOnlySpan<double> samples, ReadOnlySpan<double> parametersU,
        ReadOnlySpan<double> parametersV, int degreeU, int degreeV) =>
        BSplineSurface.InterpolateScalarGrid(samples, parametersU, parametersV, degreeU, degreeV);

    /// <summary>Gets the degree in U.</summary>
    public int DegreeU { get; }

    /// <summary>Gets the degree in V.</summary>
    public int DegreeV { get; }

    /// <summary>Gets the number of coefficient rows along U.</summary>
    public int CoefficientCountU { get; }

    /// <summary>Gets the number of coefficients along V in each row.</summary>
    public int CoefficientCountV { get; }

    /// <summary>Gets the coefficients with V varying fastest.</summary>
    public ReadOnlySpan<double> Coefficients => _coefficients;

    /// <summary>Gets the expanded U knots.</summary>
    public ReadOnlySpan<double> KnotsU => _knotsU;

    /// <summary>Gets the expanded V knots.</summary>
    public ReadOnlySpan<double> KnotsV => _knotsV;

    /// <summary>Gets the complete U knot interval.</summary>
    public ParameterInterval DomainU => new(_knotsU[0], _knotsU[^1]);

    /// <summary>Gets the complete V knot interval.</summary>
    public ParameterInterval DomainV => new(_knotsV[0], _knotsV[^1]);

    /// <summary>Evaluates the scalar function at a point in the complete knot rectangle.</summary>
    /// <param name="u">The finite parameter in the U knot interval.</param>
    /// <param name="v">The finite parameter in the V knot interval.</param>
    /// <param name="sideU">The limit to use at an interior U knot.</param>
    /// <param name="sideV">The limit to use at an interior V knot.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The result exceeds double precision's finite range.</exception>
    public double Evaluate(double u, double v, SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        var spanU = SplineBasis.FindFunctionSpan(_knotsU, DegreeU, u, sideU, nameof(u));
        var spanV = SplineBasis.FindFunctionSpan(_knotsV, DegreeV, v, sideV, nameof(v));
        var widthU = DegreeU + 1;
        var widthV = DegreeV + 1;
        Span<ScaledNumber> basisU = widthU <= 128 ? stackalloc ScaledNumber[widthU] : new ScaledNumber[widthU];
        Span<ScaledNumber> basisV = widthV <= 128 ? stackalloc ScaledNumber[widthV] : new ScaledNumber[widthV];
        SplineBasis.EvaluateTaylor(_knotsU, DegreeU, spanU, u, 0, basisU);
        SplineBasis.EvaluateTaylor(_knotsV, DegreeV, spanV, v, 0, basisV);

        var offset = (spanU - DegreeU) * CoefficientCountV + spanV - DegreeV;
        var result = default(ScaledNumber);
        foreach (var basis in basisU)
        {
            var row = SplineBasis.EvaluateLinearCombination(_coefficients.AsSpan(offset, widthV), basisV);
            result = result.Add(basis.Multiply(row));
            offset += CoefficientCountV;
        }
        return SplineBasis.ToFiniteFunctionValue(result);
    }
}
