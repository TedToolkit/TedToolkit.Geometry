// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/teeth/bspline.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A checked polynomial B-spline for use as a planar tooth outline segment.</summary>
public sealed partial class ToothSplineCurve
{
    /// <summary>The highest degree supported for a tooth outline segment.</summary>
    public const int MaximumDegree = 9;

    /// <summary>The maximum number of control points in a tooth outline segment.</summary>
    public const int MaximumControlPoints = 50_000;

    private readonly Point2d[] _controls;
    private readonly double[] _knots;
    private readonly bool _clampedStart;
    private readonly bool _clampedEnd;

    /// <summary>Copies a continuous spline's finite planar controls and expanded knot vector.</summary>
    /// <param name="degree">The degree from 1 through <see cref="MaximumDegree"/>.</param>
    /// <param name="controlPoints">More controls than the degree, up to <see cref="MaximumControlPoints"/>.</param>
    /// <param name="knots">The nondecreasing knot vector with control count plus degree plus one entries.</param>
    /// <exception cref="ArgumentException">The control or knot data is invalid, the active interval is empty,
    /// or an interior knot occurs more times than the degree.</exception>
    public ToothSplineCurve(int degree, ReadOnlySpan<Point2d> controlPoints, ReadOnlySpan<double> knots)
    {
        Domain = ValidateDomain(degree, controlPoints, knots, MaximumDegree);
        Degree = degree;
        _controls = controlPoints.ToArray();
        _knots = knots.ToArray();
        _clampedStart = knots[0] == Domain.Min && knots[degree + 1] > Domain.Min;
        _clampedEnd = knots[^1] == Domain.Max && knots[controlPoints.Length - 1] < Domain.Max;
    }

    /// <summary>Gets the polynomial degree.</summary>
    public int Degree { get; }

    /// <summary>Gets the Cartesian control points in order.</summary>
    public ReadOnlySpan<Point2d> ControlPoints => _controls;

    /// <summary>Gets the expanded knot vector.</summary>
    public ReadOnlySpan<double> Knots => _knots;

    /// <summary>Gets the active domain between knot indices equal to the degree and the number of controls.</summary>
    public ParameterInterval Domain { get; }

    /// <summary>Extracts the ordered Bézier control polygons of the active knot spans.</summary>
    /// <remarks>Each polygon has degree plus one controls. Joined spans share a represented endpoint.</remarks>
    public ImmutableArray<ImmutableArray<Point2d>> GetBezierControlSpans()
    {
        var spans = ToSpatialProfileCurve().GetBezierSpans();
        return [.. ToothSectionPiece.JoinBezierControls(spans).Select(controls =>
            ImmutableArray.CreateRange(controls.Select(p => new Point2d(p.X, p.Y))))];
    }

    /// <summary>Gets the distinct break parameters including the endpoints, in ascending order.</summary>
    public ImmutableArray<double> GetBreakParameters()
    {
        var parameters = ImmutableArray.CreateBuilder<double>();
        parameters.Add(Domain.Min);
        for (var index = Degree + 1; index <= _controls.Length; index++)
            if (_knots[index] > parameters[^1])
                parameters.Add(_knots[index]);
        return parameters.ToImmutable();
    }

    internal ToothSplineCurve Rotate(double sine, double cosine)
    {
        var points = new Point2d[_controls.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = ToothOutline.Rotate(_controls[i], sine, cosine);
        return new(Degree, points, _knots);
    }

    internal BSplineCurve ToSpatialProfileCurve() => ToothSectionPiece.LiftSpline(Degree, _controls, _knots);

    internal ToothSplineCurve Reverse()
    {
        var points = new Point2d[_controls.Length];
        var knots = new double[_knots.Length];
        var sum = _knots[0] + _knots[^1];
        for (var i = 0; i < points.Length; i++)
            points[i] = _controls[^(i + 1)];
        for (var i = 0; i < knots.Length; i++)
            knots[i] = sum - _knots[^(i + 1)];
        return new(Degree, points, knots);
    }

    /// <summary>Evaluates the spline after clipping the parameter to the active domain.</summary>
    /// <remarks>Evaluation at an endpoint with exactly degree plus one repeated knots returns its control point.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is NaN.</exception>
    /// <exception cref="ArithmeticException">A knot difference prevents evaluation or the position is nonfinite.</exception>
    public Point2d Evaluate(double parameter)
    {
        if (double.IsNaN(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        parameter = Math.Clamp(parameter, Domain.Min, Domain.Max);
        if (parameter == Domain.Min && _clampedStart)
            return _controls[0];
        if (parameter == Domain.Max && _clampedEnd)
            return _controls[^1];

        // The native basis uses the sum of its left and right offsets as the divisor.
        var span = FindSpan(parameter);
        Span<double> basis = stackalloc double[Degree + 1];
        basis[0] = 1;
        for (var order = 1; order <= Degree; order++)
        {
            var saved = 0d;
            for (var i = 0; i < order; i++)
            {
                var left = parameter - _knots[span + i + 1 - order];
                var right = _knots[span + i + 1] - parameter;
                var divisor = right + left;
                if (Math.Abs(divisor) <= 1e-24)
                    throw new ArithmeticException("A knot difference prevents tooth spline evaluation.");
                var previous = basis[i];
                basis[i] = saved + previous * (right / divisor);
                saved = previous * (left / divisor);
            }
            basis[order] = saved;
        }
        var x = 0d;
        var y = 0d;
        for (var i = 0; i < basis.Length; i++)
        {
            var point = _controls[span - Degree + i];
            x += basis[i] * point.X;
            y += basis[i] * point.Y;
        }
        if (!(double.IsFinite(x) && double.IsFinite(y)))
            throw new ArithmeticException("The tooth spline position exceeds the finite coordinate range.");
        return new(x, y);
    }

    internal int FindSpan(double parameter)
    {
        const double endpointKnotTolerance = 1e-12;
        var last = _controls.Length - 1;
        if (parameter <= Domain.Min)
        {
            var first = Degree;
            while (first < last && _knots[first + 1] < _knots[first] + endpointKnotTolerance)
                first++;
            return first;
        }
        if (parameter >= Domain.Max)
        {
            while (last > Degree && _knots[last + 1] < _knots[last] + endpointKnotTolerance)
                last--;
            return last;
        }
        return SplineBasis.FindSpan(_knots, Degree, parameter, SplineKnotSide.Right);
    }

    internal static ParameterInterval ValidateDomain(int degree, ReadOnlySpan<Point2d> controlPoints,
        ReadOnlySpan<double> knots, int maximumDegree)
    {
        if (degree < 1 || degree > maximumDegree || controlPoints.Length <= degree || controlPoints.Length > MaximumControlPoints)
            throw new ArgumentException("The degree or control count is outside the supported tooth spline range.", nameof(controlPoints));
        if (knots.Length != controlPoints.Length + degree + 1)
            throw new ArgumentException("The knot count must equal the control count plus degree plus one.", nameof(knots));
        foreach (var point in controlPoints)
            if (!point.IsFinite)
                throw new ArgumentException("The control points must be finite.", nameof(controlPoints));
        var from = knots[degree];
        var to = knots[controlPoints.Length];
        if (!(from < to))
            throw new ArgumentException("The active knot interval must be nonempty.", nameof(knots));
        for (var i = 0; i < knots.Length; i++)
        {
            var knot = knots[i];
            if (!double.IsFinite(knot) || (i > 0 && knot < knots[i - 1]))
                throw new ArgumentException("Knots must be finite and nondecreasing.", nameof(knots));
            if (knot > from && knot < to && i >= degree && knot == knots[i - degree])
                throw new ArgumentException("Interior knot multiplicity cannot exceed the degree.", nameof(knots));
        }
        return new(from, to);
    }
}
