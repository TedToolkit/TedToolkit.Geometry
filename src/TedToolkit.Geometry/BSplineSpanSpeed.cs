// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SpanSpeed in nurbs/b_spline_curve/speed.rs.

namespace TedToolkit.Geometry;

/// <summary>Evaluates the speed of a single B-spline knot span using differences of its control points.</summary>
public sealed class BSplineSpanSpeed
{
    private readonly BSplineCurve _curve;
    private readonly int _span;
    private readonly Vector3d[] _centered;
    private readonly Vector3d[] _derivative;
    private readonly double[]? _weights;
    private readonly double[]? _weightDerivative;

    internal BSplineSpanSpeed(BSplineCurve curve, int span)
    {
        _curve = curve;
        _span = span;
        var degree = curve.Degree;
        var first = span - degree;
        var points = curve.ControlPoints.Slice(first, degree + 1);
        var knots = curve.Knots;
        Interval = new(knots[span], knots[span + 1]);
        FirstControlPoint = points[0];
        IsConstant = true;
        _centered = new Vector3d[points.Length];
        var size = 0d;
        for (var i = 1; i < points.Length; i++)
        {
            IsConstant &= points[i] == FirstControlPoint;
            _centered[i] = points[i].OffsetFrom(FirstControlPoint);
            size = Math.Max(size, _centered[i].Length);
        }
        if (IsConstant)
        {
            _derivative = [];
            return;
        }

        var rational = !curve.Weights.IsEmpty;
        var ratio = 1d;
        if (rational)
        {
            _weights = curve.Weights.Slice(first, degree + 1).ToArray();
            _weightDerivative = new double[degree];
            var smallest = _weights[0];
            var largest = smallest;
            foreach (var weight in _weights)
            {
                smallest = Math.Min(smallest, weight);
                largest = Math.Max(largest, weight);
            }
            ratio = largest / smallest;
            var weightPower = Math.ILogB(largest);
            for (var i = 0; i < _weights.Length; i++)
            {
                // The stored controls are Cartesian, so form w_i (P_i - P_0)
                // directly. A common power of two preserves the rational ratios.
                _weights[i] = Math.ScaleB(_weights[i], -weightPower);
                if (_weights[i] < Math.ScaleB(1, -1022))
                    throw new ArithmeticException("The span weight range exceeds the precision of the difference form.");
                _centered[i] = _centered[i].Scale(_weights[i]);
            }
        }

        _derivative = new Vector3d[degree];
        for (var i = 0; i < degree; i++)
        {
            var width = knots[span + i + 1] - knots[first + i + 1];
            var difference = rational ? _centered[i + 1].Subtract(_centered[i]) : points[i + 1].OffsetFrom(points[i]);
            _derivative[i] = difference.Divide(width).Scale(degree);
            if (_weights is not null && _weightDerivative is not null)
                _weightDerivative[i] = ((_weights[i + 1] - _weights[i]) / width) * degree;
            if (!_derivative[i].IsFinite || (_weightDerivative is not null && !double.IsFinite(_weightDerivative[i])))
                throw new ArithmeticException("The span derivative control polygon exceeds the finite coordinate range.");
        }

        var operations = checked(7 * degree + (rational ? 24 : 12));
        var factor = rational ? 11 : 2;
        var rounding = ScaledNumber.From(size).Multiply(ScaledNumber.From(CertifiedGeometry.Gamma(operations) * factor * degree))
            .Multiply(ScaledNumber.From(ratio)).Divide(ScaledNumber.From(Interval.Length)).ToDouble();
        RoundingBound = Math.BitIncrement(rounding);
        if (!double.IsFinite(RoundingBound))
            throw new ArithmeticException("The span speed rounding bound exceeds the finite double-precision range.");
    }

    /// <summary>Gets the closed interval over which this span is evaluated, including its own value at both knots.</summary>
    public ParameterInterval Interval { get; }

    /// <summary>Gets the first active Cartesian control point of the span.</summary>
    public Point3d FirstControlPoint { get; }

    /// <summary>Gets whether the span's active control points coincide exactly.</summary>
    public bool IsConstant { get; }

    /// <summary>Gets the absolute rounding bound for the computed derivative, before taking its Euclidean norm.</summary>
    /// <remarks>The bound depends on the span's control differences and weight ratio.</remarks>
    public double RoundingBound { get; }

    /// <summary>Evaluates the speed at a parameter in the closed knot span.</summary>
    /// <param name="parameter">The parameter, including either endpoint.</param>
    /// <returns>The nonnegative Euclidean norm of the first derivative from within the span.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter lies outside the span.</exception>
    /// <exception cref="ArithmeticException">The speed cannot be represented as a finite double.</exception>
    public double Evaluate(double parameter)
    {
        ValidateParameter(parameter);
        if (IsConstant)
            return 0;

        var count = _curve.Degree + 1;
        Span<double> rows = count <= 64 ? stackalloc double[2 * count] : new double[checked(2 * count)];
        SplineBasis.EvaluateDegreeRows(_curve.Knots, parameter, _span, _curve.Degree, _curve.Degree - 1, rows);
        var full = rows[..count];
        var lower = rows.Slice(count, count - 1);
        var derivative = WeightedSum(_derivative, lower);
        if (_weights is not null && _weightDerivative is not null)
        {
            var weight = Dot(_weights, full);
            var offset = WeightedSum(_centered, full).Divide(weight);
            derivative = derivative.Subtract(offset.Scale(Dot(_weightDerivative, lower))).Divide(weight);
        }
        var speed = derivative.Length;
        if (!double.IsFinite(speed))
            throw new ArithmeticException("The span speed exceeds the finite coordinate range.");
        return speed;
    }

    /// <summary>Evaluates the point relative to the span's first active control point.</summary>
    /// <param name="parameter">The parameter, including either endpoint.</param>
    /// <returns>The Cartesian displacement, computed before adding the control point's coordinates.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter lies outside the span.</exception>
    /// <exception cref="ArithmeticException">The displacement cannot be represented as a finite vector.</exception>
    public Vector3d EvaluateOffset(double parameter)
    {
        ValidateParameter(parameter);
        if (IsConstant)
            return default;

        var count = _curve.Degree + 1;
        Span<double> basis = count <= 64 ? stackalloc double[count] : new double[count];
        SplineBasis.EvaluateDegreeRows(_curve.Knots, parameter, _span, _curve.Degree, _curve.Degree, basis);
        var offset = WeightedSum(_centered, basis);
        if (_weights is not null)
            offset = offset.Divide(Dot(_weights, basis));
        return offset.IsFinite ? offset : throw new ArithmeticException("The span displacement exceeds the finite coordinate range.");
    }

    private void ValidateParameter(double parameter)
    {
        if (!(Interval.Min <= parameter && parameter <= Interval.Max))
            throw new ArgumentOutOfRangeException(nameof(parameter));
    }

    private static Vector3d WeightedSum(ReadOnlySpan<Vector3d> values, ReadOnlySpan<double> coefficients)
    {
        var sum = default(Vector3d);
        for (var i = 0; i < values.Length; i++)
            sum = sum.Add(values[i].Scale(coefficients[i]));
        return sum;
    }

    private static double Dot(ReadOnlySpan<double> values, ReadOnlySpan<double> coefficients)
    {
        var sum = 0d;
        for (var i = 0; i < values.Length; i++)
            sum += values[i] * coefficients[i];
        return sum;
    }
}

public sealed partial class BSplineCurve
{
    /// <summary>Prepares a speed evaluator for the active knot span containing the parameter.</summary>
    /// <param name="parameter">A parameter in the closed active domain.</param>
    /// <param name="side">The span to choose at an interior knot. Domain endpoints use their in-domain span.</param>
    /// <returns>An evaluator for repeated speed and relative position queries within that span.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The span's data exceeds the finite range of the evaluator.</exception>
    public BSplineSpanSpeed GetSpanSpeed(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        if (!(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        return new(this, SplineBasis.FindSpan(_knots, Degree, parameter, side));
    }
}
