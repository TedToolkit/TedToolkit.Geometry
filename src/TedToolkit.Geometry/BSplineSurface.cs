// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from N_SrfDerivs and the polynomial and rational surface basis
// derivatives in SMLib's NL_SrfNurb.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>
/// An immutable tensor-product B-spline surface, clamped and non-periodic in both directions.
/// </summary>
public sealed class BSplineSurface
{
    private readonly double[] _knotsU;
    private readonly double[] _knotsV;
    private readonly Point3d[] _controlPoints;
    private readonly double[] _weights;
    private readonly int _countV;

    /// <summary>Constructs a polynomial or rational surface and copies its data.</summary>
    /// <param name="degreeU">The positive polynomial degree in U.</param>
    /// <param name="degreeV">The positive polynomial degree in V.</param>
    /// <param name="controlPoints">
    /// Finite Cartesian points in a flat grid with V varying fastest. Each axis has
    /// knot count minus degree minus one control points.
    /// </param>
    /// <param name="knotsU">The expanded nondecreasing U knots, with clamped endpoints.</param>
    /// <param name="knotsV">The expanded nondecreasing V knots, with clamped endpoints.</param>
    /// <param name="weights">Empty for a polynomial surface or one positive finite weight per grid point.</param>
    /// <exception cref="ArgumentException">The surface data does not satisfy the stated constraints.</exception>
    public BSplineSurface(
        int degreeU,
        int degreeV,
        ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV,
        ReadOnlySpan<double> weights = default)
    {
        if (degreeU < 1 || knotsU.Length < 2L * degreeU + 2)
            throw new ArgumentOutOfRangeException(nameof(degreeU));
        if (degreeV < 1 || knotsV.Length < 2L * degreeV + 2)
            throw new ArgumentOutOfRangeException(nameof(degreeV));

        var countU = knotsU.Length - degreeU - 1;
        var countV = knotsV.Length - degreeV - 1;
        if (controlPoints.Length != (long)countU * countV)
            throw new ArgumentException("The control point count must match the U/V knot grid.", nameof(controlPoints));
        if (!weights.IsEmpty && weights.Length != controlPoints.Length)
            throw new ArgumentException("Provide one weight per control point.", nameof(weights));

        foreach (var point in controlPoints)
        {
            if (!point.IsFinite)
                throw new ArgumentException("Control point coordinates must be finite.", nameof(controlPoints));
        }

        foreach (var weight in weights)
        {
            if (!double.IsFinite(weight) || weight <= 0)
                throw new ArgumentException("Weights must be positive and finite.", nameof(weights));
        }

        SplineBasis.ValidateKnots(knotsU, degreeU, countU, nameof(knotsU));
        SplineBasis.ValidateKnots(knotsV, degreeV, countV, nameof(knotsV));
        DegreeU = degreeU;
        DegreeV = degreeV;
        _countV = countV;
        _knotsU = knotsU.ToArray();
        _knotsV = knotsV.ToArray();
        _controlPoints = controlPoints.ToArray();
        _weights = weights.ToArray();
    }

    /// <summary>Gets the polynomial degree in U.</summary>
    public int DegreeU { get; }

    /// <summary>Gets the polynomial degree in V.</summary>
    public int DegreeV { get; }

    /// <summary>Gets the inclusive U domain.</summary>
    public (double Start, double End) DomainU => (_knotsU[0], _knotsU[^1]);

    /// <summary>Gets the inclusive V domain.</summary>
    public (double Start, double End) DomainV => (_knotsV[0], _knotsV[^1]);

    /// <summary>Evaluates the Cartesian position in the closed parameter domain.</summary>
    /// <param name="u">A finite parameter in the U domain.</param>
    /// <param name="v">A finite parameter in the V domain.</param>
    /// <returns>The point on the surface.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite or outside its domain.</exception>
    /// <exception cref="ArithmeticException">The position could not be computed as a finite point.</exception>
    public Point3d Evaluate(double u, double v) => EvaluateCore(u, v, includeDerivatives: false).Point;

    /// <summary>
    /// Evaluates the position and first partials. For each axis, an interior knot
    /// uses the span to its right and the final endpoint uses the span to its left.
    /// </summary>
    /// <param name="u">A finite parameter in the U domain.</param>
    /// <param name="v">A finite parameter in the V domain.</param>
    /// <returns>The point and the unnormalized first partials in U and V.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite or outside its domain.</exception>
    /// <exception cref="ArithmeticException">The point or a partial could not be computed as a finite value.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateCore(u, v, includeDerivatives: true);

    private (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateCore(
        double u, double v, bool includeDerivatives)
    {
        if (!(u >= _knotsU[0] && u <= _knotsU[^1]))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!(v >= _knotsV[0] && v <= _knotsV[^1]))
            throw new ArgumentOutOfRangeException(nameof(v));

        var sizeU = DegreeU + 1;
        var sizeV = DegreeV + 1;
        var basisSize = sizeU + sizeV;
        var scratchLength = includeDerivatives ? 2 * basisSize : basisSize;
        Span<double> scratch = scratchLength <= 256
            ? stackalloc double[scratchLength]
            : new double[scratchLength];
        var basisU = scratch[..sizeU];
        var basisV = scratch.Slice(sizeU, sizeV);
        var partialU = includeDerivatives ? scratch.Slice(basisSize, sizeU) : Span<double>.Empty;
        var partialV = includeDerivatives ? scratch[(basisSize + sizeU)..] : Span<double>.Empty;
        var startU = SplineBasis.Evaluate(_knotsU, u, basisU, partialU);
        var startV = SplineBasis.Evaluate(_knotsV, v, basisV, partialV);
        var first = startU * _countV + startV;

        var rational = _weights.Length != 0;
        var (total, weightU, weightV, scale) = rational
            ? SumWeights(first, basisU, basisV, partialU, partialV)
            : (1.0, 0.0, 0.0, 1.0);
        var position = new Vector3d();
        var du = new Vector3d();
        var dv = new Vector3d();
        var origin = _controlPoints[first];
        for (var row = 0; row < sizeU; row++)
        {
            for (var column = 0; column < sizeV; column++)
            {
                var index = first + row * _countV + column;
                var point = _controlPoints[index];
                var weight = rational ? _weights[index] / scale : 1.0;
                var basis = basisU[row] * basisV[column] * weight / total;
                position = Accumulate(position, point, default, basis);
                if (includeDerivatives)
                {
                    var coefficientU = (partialU[row] * basisV[column] * weight - weightU * basis) / total;
                    var coefficientV = (basisU[row] * partialV[column] * weight - weightV * basis) / total;
                    du = Accumulate(du, point, origin, coefficientU);
                    dv = Accumulate(dv, point, origin, coefficientV);
                }
            }
        }

        if (!position.IsFinite || !du.IsFinite || !dv.IsFinite)
            throw new ArithmeticException("Surface evaluation exceeded the finite double-precision range.");

        return (new Point3d(position.X, position.Y, position.Z), du, dv);
    }

    private (double Total, double DerivativeU, double DerivativeV, double Scale) SumWeights(
        int first,
        ReadOnlySpan<double> basisU,
        ReadOnlySpan<double> basisV,
        ReadOnlySpan<double> partialU,
        ReadOnlySpan<double> partialV)
    {
        var scale = 0.0;
        for (var row = 0; row < basisU.Length; row++)
        {
            for (var column = 0; column < basisV.Length; column++)
                scale = Math.Max(scale, _weights[first + row * _countV + column]);
        }

        double total = 0, derivativeU = 0, derivativeV = 0;
        for (var row = 0; row < basisU.Length; row++)
        {
            for (var column = 0; column < basisV.Length; column++)
            {
                var weight = _weights[first + row * _countV + column] / scale;
                total += basisU[row] * basisV[column] * weight;
                if (!partialU.IsEmpty)
                {
                    derivativeU += partialU[row] * basisV[column] * weight;
                    derivativeV += basisU[row] * partialV[column] * weight;
                }
            }
        }

        if (total == 0)
            throw new ArithmeticException("The rational basis denominator underflowed.");

        return (total, derivativeU, derivativeV, scale);
    }

    private static Vector3d Accumulate(Vector3d sum, Point3d point, Point3d origin, double coefficient)
    {
        if (coefficient == 0)
            return sum;

        return new Vector3d(
            sum.X + coefficient * (point.X - origin.X),
            sum.Y + coefficient * (point.Y - origin.Y),
            sum.Z + coefficient * (point.Z - origin.Z));
    }
}
