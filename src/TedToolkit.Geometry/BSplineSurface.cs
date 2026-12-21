// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from N_SrfDerivs and the polynomial and rational surface basis
// derivatives in SMLib's NL_SrfNurb.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>
/// An immutable, non-periodic tensor-product B-spline surface.
/// </summary>
public sealed partial class BSplineSurface : ISurface3d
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
        : this(degreeU, degreeV, controlPoints, knotsU, knotsV, weights, requireClamped: true)
    {
    }

    private BSplineSurface(
        int degreeU, int degreeV, ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, ReadOnlySpan<double> weights,
        bool requireClamped, bool allowBreaks = false)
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

        SplineBasis.ValidateKnots(knotsU, degreeU, countU, nameof(knotsU), requireClamped, allowBreaks);
        SplineBasis.ValidateKnots(knotsV, degreeV, countV, nameof(knotsV), requireClamped, allowBreaks);
        HasInteriorBreaks = allowBreaks && (HasFullBreak(knotsU, degreeU, countU) || HasFullBreak(knotsV, degreeV, countV));
        DegreeU = degreeU;
        DegreeV = degreeV;
        _countV = countV;
        _knotsU = knotsU.ToArray();
        _knotsV = knotsV.ToArray();
        _controlPoints = controlPoints.ToArray();
        _weights = weights.ToArray();
    }

    /// <summary>Creates a polynomial or rational surface with knot vectors that may have unclamped ends.</summary>
    /// <param name="degreeU">The positive polynomial degree in U.</param>
    /// <param name="degreeV">The positive polynomial degree in V.</param>
    /// <param name="controlPoints">Finite Cartesian controls, with V varying fastest.</param>
    /// <param name="knotsU">The finite expanded U knots. The active range starts at the degree and ends at the U control count.</param>
    /// <param name="knotsV">The finite expanded V knots. The active range starts at the degree and ends at the V control count.</param>
    /// <param name="weights">Empty for a polynomial surface or one positive finite weight per control point.</param>
    /// <exception cref="ArgumentException">The grid, degree, knot vector, or weights are invalid.</exception>
    public static BSplineSurface CreateUnclamped(
        int degreeU, int degreeV, ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, ReadOnlySpan<double> weights = default) =>
        new(degreeU, degreeV, controlPoints, knotsU, knotsV, weights, requireClamped: false);

    /// <summary>Creates a surface whose expanded knot vectors may have unclamped ends and full interior breaks.</summary>
    /// <param name="degreeU">The positive polynomial degree in U.</param>
    /// <param name="degreeV">The positive polynomial degree in V.</param>
    /// <param name="controlPoints">Finite Cartesian controls, with V varying fastest.</param>
    /// <param name="knotsU">Finite nondecreasing U knots, with multiplicity at most degree plus one.</param>
    /// <param name="knotsV">Finite nondecreasing V knots, with multiplicity at most degree plus one.</param>
    /// <param name="weights">Empty for a polynomial surface or one positive finite weight per control point.</param>
    /// <remarks>At a full-multiplicity interior knot the limits from the two sides may differ. Default evaluation uses the
    /// right side. The explicit side overload of <see cref="EvaluateWithDerivatives(double, double, SplineKnotSide, SplineKnotSide)"/>
    /// reads either owning limit.</remarks>
    /// <exception cref="ArgumentException">The data is invalid or an active domain has zero width.</exception>
    public static BSplineSurface FromControlNet(int degreeU, int degreeV, ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, ReadOnlySpan<double> weights = default) =>
        new(degreeU, degreeV, controlPoints, knotsU, knotsV, weights, requireClamped: false, allowBreaks: true);

    internal bool HasInteriorBreaks { get; }

    private static bool HasFullBreak(ReadOnlySpan<double> knots, int degree, int count)
    {
        var start = knots[degree];
        var end = knots[count];
        for (var i = degree + 1; i < count - degree; i++)
            if (knots[i] > start && knots[i] < end && knots[i] == knots[i + degree])
                return true;
        return false;
    }

    /// <summary>Gets the polynomial degree in U.</summary>
    public int DegreeU { get; }

    /// <summary>Gets the polynomial degree in V.</summary>
    public int DegreeV { get; }

    /// <summary>Gets the control grid size in U.</summary>
    public int ControlPointCountU => _controlPoints.Length / _countV;

    /// <summary>Gets the control grid size in V.</summary>
    public int ControlPointCountV => _countV;

    /// <summary>Gets the Cartesian control grid, with V varying fastest.</summary>
    public ReadOnlySpan<Point3d> ControlPoints => _controlPoints;

    /// <summary>Gets the expanded U knot vector, including any exterior knots.</summary>
    public ReadOnlySpan<double> KnotsU => _knotsU;

    /// <summary>Gets the expanded V knot vector, including any exterior knots.</summary>
    public ReadOnlySpan<double> KnotsV => _knotsV;

    /// <summary>Gets the weights in control grid order, or an empty span for a polynomial surface.</summary>
    public ReadOnlySpan<double> Weights => _weights;

    /// <summary>Gets the inclusive active U domain.</summary>
    public (double Start, double End) DomainU => (_knotsU[DegreeU], _knotsU[ControlPointCountU]);

    /// <summary>Gets the inclusive active V domain.</summary>
    public (double Start, double End) DomainV => (_knotsV[DegreeV], _knotsV[_countV]);

    /// <summary>Gets the U and V Greville abscissae of a control grid point.</summary>
    /// <exception cref="ArgumentOutOfRangeException">An index is outside the control grid.</exception>
    public Point2d GetGrevilleCoordinates(int uIndex, int vIndex)
    {
        if ((uint)uIndex >= _controlPoints.Length / _countV)
            throw new ArgumentOutOfRangeException(nameof(uIndex));
        if ((uint)vIndex >= _countV)
            throw new ArgumentOutOfRangeException(nameof(vIndex));
        return new(SplineKnots.Average(_knotsU.AsSpan(uIndex + 1, DegreeU)),
            SplineKnots.Average(_knotsV.AsSpan(vIndex + 1, DegreeV)));
    }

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

    /// <summary>Evaluates the position and first partials from the specified side of each interior knot.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="sideU">The U side to evaluate at an interior knot.</param>
    /// <param name="sideV">The V side to evaluate at an interior knot.</param>
    /// <returns>The point and unnormalized partials. At an endpoint only the interior side is used.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside its domain or a side is invalid.</exception>
    /// <exception cref="ArithmeticException">The point or a partial could not be computed as a finite value.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        if (sideU is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideU));
        if (sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideV));
        return EvaluateCore(u, v, includeDerivatives: true, sideU, sideV);
    }

    private (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateCore(
        double u, double v, bool includeDerivatives,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (!(u >= DomainU.Start && u <= DomainU.End))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!(v >= DomainV.Start && v <= DomainV.End))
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
        var startU = SplineBasis.Evaluate(_knotsU, u, basisU, partialU, sideU);
        var startV = SplineBasis.Evaluate(_knotsV, v, basisV, partialV, sideV);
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

    internal (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateForTrim(Point2d parameters) =>
        parameters.X >= DomainU.Start && parameters.X <= DomainU.End &&
        parameters.Y >= DomainV.Start && parameters.Y <= DomainV.End
            ? EvaluateCore(parameters.X, parameters.Y, includeDerivatives: true)
            : CertifiedSplinePartials.ContinueBoundary(new(this), parameters, includeDerivatives: true);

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
