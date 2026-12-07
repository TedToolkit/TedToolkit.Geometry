// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the homogeneous control access and evaluation in SmBSplineCurve.cpp and NL_CrvNurb.cpp, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An immutable B-spline with explicitly weighted controls, including zero and signed weights.</summary>
/// <remarks>
/// The homogeneous spline is defined over its full parameter domain. Cartesian projection requires
/// a finite result and a nonzero evaluated weight. Algorithms for positive Cartesian control nets
/// can use the result of <see cref="TryToBSplineCurve"/> when conversion is possible.
/// </remarks>
public sealed partial class HomogeneousBSplineCurve : ICurve3d
{
    private readonly HomogeneousPoint3d[] _controls;
    private readonly double[] _knots;

    /// <summary>Copies a homogeneous control net and an expanded knot vector.</summary>
    /// <param name="degree">The nonnegative degree, below the control point count.</param>
    /// <param name="controlPoints">Finite numerator coordinates and finite weights.</param>
    /// <param name="knots">Finite nondecreasing knots, with multiplicity at most degree plus one.</param>
    /// <exception cref="ArgumentException">The control net, knot vector, or active parameter domain is invalid.</exception>
    public HomogeneousBSplineCurve(int degree, ReadOnlySpan<HomogeneousPoint3d> controlPoints, ReadOnlySpan<double> knots)
    {
        if (degree < 0 || degree >= controlPoints.Length)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (knots.Length != (long)controlPoints.Length + degree + 1)
            throw new ArgumentException("Knot count must equal the control count plus degree plus one.", nameof(knots));
        foreach (var control in controlPoints)
            if (!control.Numerator.IsFinite || !double.IsFinite(control.Weight))
                throw new ArgumentException("Homogeneous controls must be finite.", nameof(controlPoints));

        SplineBasis.ValidateKnots(knots, degree, controlPoints.Length, nameof(knots), requireClamped: false, allowBreaks: true);
        Degree = degree;
        _controls = controlPoints.ToArray();
        _knots = knots.ToArray();
    }

    /// <summary>Constructs a control net from a knot vector with one copy of each outermost knot omitted.</summary>
    /// <param name="degree">The positive degree, below the control point count.</param>
    /// <param name="controlPoints">Finite numerator coordinates and finite weights.</param>
    /// <param name="compactKnots">The knot vector with its first and last entries removed.</param>
    /// <exception cref="ArgumentException">The control net, compact knots, or active domain is invalid.</exception>
    public static HomogeneousBSplineCurve FromCompactKnots(int degree, ReadOnlySpan<HomogeneousPoint3d> controlPoints,
        ReadOnlySpan<double> compactKnots)
    {
        if (degree < 1 || degree >= controlPoints.Length)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (compactKnots.Length != (long)controlPoints.Length + degree - 1 || compactKnots.Length > Array.MaxLength - 2)
            throw new ArgumentException("The compact knot count must equal the control count plus degree minus one.", nameof(compactKnots));
        var knots = new double[compactKnots.Length + 2];
        compactKnots.CopyTo(knots.AsSpan(1));
        knots[0] = compactKnots[0];
        knots[^1] = compactKnots[^1];
        return new(degree, controlPoints, knots);
    }

    /// <summary>The polynomial degree of the homogeneous spline.</summary>
    public int Degree { get; }

    /// <summary>The weighted control points in traversal order.</summary>
    public ReadOnlySpan<HomogeneousPoint3d> ControlPoints => _controls;

    /// <summary>The expanded knot vector, including exterior knots.</summary>
    public ReadOnlySpan<double> Knots => _knots;

    /// <summary>Lists the knots whose multiplicity is at least the degree, in knot order.</summary>
    /// <param name="start">The excluded lower endpoint of the search interval.</param>
    /// <param name="end">The excluded upper endpoint of the search interval.</param>
    /// <returns>One parameter per joint strictly between the two endpoints.</returns>
    public double[] GetJointParameters(double start, double end) => SplineBasis.FindJoints(_knots, Degree, start, end);

    /// <summary>The lower bound of the active parameter domain.</summary>
    public double DomainStart => _knots[Degree];

    /// <summary>The upper bound of the active parameter domain.</summary>
    public double DomainEnd => _knots[_controls.Length];

    internal static HomogeneousBSplineCurve FromCartesianCurve(BSplineCurve curve)
    {
        var controls = new HomogeneousPoint3d[curve.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = HomogeneousPoint3d.FromCartesian(curve.ControlPoints[i], curve.Weights.IsEmpty ? 1 : curve.Weights[i]);
        return new(curve.Degree, controls, curve.Knots);
    }

    internal HomogeneousBSplineCurve TransformAffine(Transform3d transform)
    {
        var points = new HomogeneousPoint3d[_controls.Length];
        var origin = transform.Origin.OffsetFrom(default);
        for (var i = 0; i < points.Length; i++)
        {
            var control = _controls[i];
            var numerator = transform.Transform(control.Numerator).Add(origin.Scale(control.Weight));
            if (!numerator.IsFinite)
                throw new ArithmeticException("A transformed homogeneous control exceeds the finite range.");
            points[i] = new(numerator, control.Weight);
        }
        return new(Degree, points, _knots);
    }

    /// <summary>Converts controls of one strict weight sign to Cartesian controls with positive weights.</summary>
    /// <param name="curve">A curve with the same knot vector and projection, or null when conversion is unavailable.</param>
    /// <returns>False for degree zero, mixed signs, a zero weight, or an unrepresentable Cartesian control.</returns>
    public bool TryToBSplineCurve([NotNullWhen(true)] out BSplineCurve? curve)
    {
        curve = null;
        var sign = Math.Sign(_controls[0].Weight);
        if (Degree == 0 || sign == 0)
            return false;
        var points = new Point3d[_controls.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var control = _controls[i];
            if (Math.Sign(control.Weight) != sign || !control.TryGetCartesianPoint(out points[i]))
                return false;
            weights[i] = Math.Abs(control.Weight);
        }
        curve = BSplineCurve.FromControlNet(Degree, points, _knots, weights);
        return true;
    }

    /// <summary>Evaluates the homogeneous numerator and weight, including at a zero evaluated weight.</summary>
    /// <param name="parameter">A finite parameter in the closed active domain.</param>
    /// <param name="side">The span to use at an interior knot. An endpoint uses its in-domain span.</param>
    /// <remarks>Each component is rounded to double. <see cref="TryEvaluate"/> projects before rounding each component.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    public HomogeneousPoint3d EvaluateHomogeneous(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<ScaledNumber> values = stackalloc ScaledNumber[4];
        EvaluateTaylor(parameter, side, values);
        return new(new(values[0].ToDouble(), values[1].ToDouble(), values[2].ToDouble()), values[3].ToDouble());
    }

    /// <summary>Evaluates a finite Cartesian position from the requested span when the projection is defined.</summary>
    /// <returns>False if the evaluated weight is zero or the point exceeds the finite range.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    public bool TryEvaluate(double parameter, out Point3d point, SplineKnotSide side = SplineKnotSide.Right) =>
        TryProjectPoint(parameter, side, out point, continueEndSpan: false);

    internal bool TryEvaluateWithinKnots(double parameter, out Point3d point, SplineKnotSide side)
    {
        point = default;
        return parameter >= _knots[0] && parameter <= _knots[^1] &&
            TryProjectPoint(parameter, side, out point, continueEndSpan: true);
    }

    private bool TryProjectPoint(double parameter, SplineKnotSide side, out Point3d point, bool continueEndSpan, bool extrapolate = false)
    {
        point = default;
        Span<ScaledNumber> values = stackalloc ScaledNumber[4];
        EvaluateTaylor(parameter, side, values, continueEndSpan, extrapolate);
        var weight = values[3];
        if (weight.IsZero)
            return false;
        var projection = new Point3d(
            values[0].Divide(weight).ToDouble(), values[1].Divide(weight).ToDouble(), values[2].Divide(weight).ToDouble());
        if (!projection.IsFinite)
            return false;
        point = projection;
        return true;
    }

    /// <summary>Evaluates the Cartesian position from the requested span.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The evaluated weight is zero or the projection is outside the finite range.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        TryEvaluate(parameter, out var point, side) ? point : throw new ArithmeticException("The curve has no finite Cartesian projection at this parameter.");

    /// <summary>Evaluates the Cartesian position and first parameter derivative.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The evaluated weight is zero or a value is outside the finite range.</exception>
    public (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[1];
        var point = EvaluateDerivatives(parameter, derivatives, side);
        return (point, derivatives[0]);
    }

    /// <summary>Evaluates the Cartesian position and first three parameter derivatives.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The evaluated weight is zero or a value is outside the finite range.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        var point = EvaluateDerivatives(parameter, derivatives, side);
        return new(point, derivatives[0], derivatives[1], derivatives[2]);
    }

    /// <summary>Returns the Cartesian position and writes derivatives starting with the first order.</summary>
    /// <param name="parameter">A finite parameter in the closed active domain.</param>
    /// <param name="derivatives">The destination. Its length determines the highest order.</param>
    /// <param name="side">The span to use at an interior knot. An endpoint uses its in-domain span.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The evaluated weight is zero or a value is outside the finite range.</exception>
    public Point3d EvaluateDerivatives(double parameter, Span<Vector3d> derivatives, SplineKnotSide side = SplineKnotSide.Right) =>
        EvaluateDerivatives(parameter, derivatives, side, extrapolate: false);

    internal Point3d EvaluateDerivatives(double parameter, Span<Vector3d> derivatives, SplineKnotSide side, bool extrapolate)
    {
        if (derivatives.IsEmpty)
            return TryProjectPoint(parameter, side, out var p, continueEndSpan: false, extrapolate) ? p :
                throw new ArithmeticException("The curve has no finite Cartesian projection at this parameter.");
        var polynomialCount = Math.Min(derivatives.Length + 1L, Degree + 1);
        if (Math.Max(3L * (derivatives.Length + 1L), 4L * polynomialCount) > Array.MaxLength)
            throw new ArithmeticException("The derivative workspace exceeds the supported array size.");

        var count = derivatives.Length + 1;
        var coefficients = (int)polynomialCount;
        Span<ScaledNumber> values = coefficients <= 32
            ? stackalloc ScaledNumber[4 * coefficients]
            : new ScaledNumber[4 * coefficients];
        EvaluateTaylor(parameter, side, values, extrapolate: extrapolate);
        var weights = values[(3 * coefficients)..];
        if (weights[0].IsZero)
            throw new ArithmeticException("The evaluated homogeneous weight is zero.");

        Span<ScaledNumber> projected = count <= 32 ? stackalloc ScaledNumber[count] : new ScaledNumber[count];
        Span<double> result = count <= 32 ? stackalloc double[3 * count] : new double[3 * count];
        for (var coordinate = 0; coordinate < 3; coordinate++)
            ProjectTaylor(values.Slice(coordinate * coefficients, coefficients), weights, projected,
                result.Slice(coordinate * count, count));

        for (var i = 1; i < count; i++)
            derivatives[i - 1] = new(result[i], result[count + i], result[2 * count + i]);
        return new(result[0], result[count], result[2 * count]);
    }
}
