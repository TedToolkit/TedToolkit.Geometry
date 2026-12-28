// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the minimum first derivative property in curve/curve/p4.rs and p7.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a minimum of the parameter speed on one spline span.</summary>
/// <param name="Parameters">The parameter of an isolated minimum, or a range with constant speed.</param>
/// <param name="Speed">The derivative magnitude in model units per unit of the original curve parameter.</param>
/// <param name="Side">The evaluation side for an isolated minimum at a knot.</param>
public readonly record struct BSplineSpeedMinimum(ParameterInterval Parameters, double Speed, SplineKnotSide Side);

/// <summary>Represents an interior speed minimum below its curve's regularity threshold.</summary>
/// <param name="Minimum">The minimum speed and its parameter or span.</param>
/// <param name="Tolerance">The speed threshold in model units per unit of the original parameter.</param>
public readonly record struct BSplineLowSpeedIssue(BSplineSpeedMinimum Minimum, double Tolerance);

public sealed partial class BSplineCurve
{
    /// <summary>Finds speed minima of the polynomial or rational pieces of the curve.</summary>
    /// <param name="interval">The closed search interval, or the full active domain when omitted.</param>
    /// <param name="cancellationToken">Cancels the scan between spans and minima.</param>
    /// <returns>Minima in span order. A shared knot can supply separate minima from its two sides.</returns>
    /// <remarks>Span endpoints are tested from inside the span. Constant-speed spans are represented by a range.
    /// Speeds retain their original parameter units even when a span is subdivided for the search.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The search interval lies outside the active domain or has zero width.</exception>
    /// <exception cref="ArithmeticException">The polynomial or speed cannot be evaluated at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The scan was canceled.</exception>
    public BSplineSpeedMinimum[] FindSpeedMinima(ParameterInterval? interval = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var domain = interval ?? new ParameterInterval(DomainStart, DomainEnd);
        if (domain.Min < DomainStart || domain.Max > DomainEnd || !(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));

        var minima = new List<BSplineSpeedMinimum>();
        var source = RefinePointQuerySpans(domain);
        for (var i = Degree; i < source._controlPoints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var min = source._knots[i];
            var max = source._knots[i + 1];
            if (min == max)
                continue;
            var first = i - Degree;
            var points = source._controlPoints.AsSpan(first, Degree + 1);
            ReadOnlySpan<double> weights = source._weights.Length == 0 ? [] : source._weights.AsSpan(first, Degree + 1);
            var derivative = BuildSpeedSlope(points, weights);
            var magnitude = MaximumControlMagnitude(derivative);
            if (magnitude == 0)
            {
                minima.Add(new(new(min, max), ReadSpeed(min, SplineKnotSide.Right), SplineKnotSide.Right));
                continue;
            }
            if (!double.IsFinite(magnitude))
                throw new ArithmeticException("The speed polynomial exceeds the finite range.");

            for (var c = 0; c < derivative.Length; c++)
                derivative[c] /= magnitude;
            var roots = IsolateBernsteinRoots(derivative, 16 * PointQueryRoundoff, exactBoundaryZeros: true);
            var work = new double[derivative.Length];
            var from = 0d;
            var sign = ReadSlope(0, roots.Count == 0 ? 1 : roots[0]);
            if (sign > 0)
                Add(min, SplineKnotSide.Right);
            for (var root = 0; root < roots.Count; root++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = roots[root];
                var next = root + 1 < roots.Count ? roots[root + 1] : 1;
                var after = ReadSlope(t, next);
                var parameter = double.Lerp(min, max, t);
                if (sign < 0 && after > 0 && t > from && parameter > min && parameter < max)
                    Add(parameter, SplineKnotSide.Right);
                (from, sign) = (t, after);
            }
            if (sign < 0)
                Add(max, SplineKnotSide.Left);

            double ReadSlope(double a, double b) => EvaluateBernstein(derivative, double.Lerp(a, b, .5), work);
        }
        return minima.ToArray();

        void Add(double t, SplineKnotSide side) => minima.Add(new(new(t, t), ReadSpeed(t, side), side));

        double ReadSpeed(double t, SplineKnotSide side)
        {
            var speed = EvaluateWithDerivative(t, side).Derivative.Length;
            return double.IsFinite(speed) ? speed : throw new ArithmeticException("The speed exceeds the finite range.");
        }
    }

    /// <summary>Finds the first interior speed minimum below the curve's regularity threshold.</summary>
    /// <param name="cancellationToken">Cancels the control, span and minima scans.</param>
    /// <returns>A measured low-speed witness, or null when the scan finds none.</returns>
    /// <remarks>The threshold is one ten-thousandth of the curve's bounding box diagonal divided by its parameter width.
    /// The check skips a point-sized control polygon and excludes isolated minima at the natural endpoints.</remarks>
    /// <exception cref="ArithmeticException">The curve cannot be analyzed at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The scan was canceled.</exception>
    public BSplineLowSpeedIssue? FindFirstLowSpeed(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var bounds = ReadSplineValidationControlBounds(cancellationToken);
        if (IsPointSizedForSplineValidation(bounds))
            return null;
        var limit = ReadSplineRegularityThreshold(domain);
        var bound = ReadBezierRegularityBounds(cancellationToken);
        if (bound is { } bezier ? BezierBoundClears(bezier.Speed, limit) :
            ReadEnclosedRegularityBounds(domain, limit, 0, cancellationToken) is { } enclosed && EnclosureClears(enclosed.Speed, limit))
            return null;
        var slack = KnotValidationZero * (1 + domain.Length);
        foreach (var minimum in FindSpeedMinima(domain, cancellationToken))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (minimum.Speed < limit && minimum.Parameters.Max > domain.Min + slack &&
                minimum.Parameters.Min < domain.Max - slack)
                return new(minimum, limit);
        }
        return null;
    }

    private static double[] BuildSpeedSlope(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights)
    {
        var (velocity, normalizedWeights) = ReadVelocityNumerator(points, weights);
        if (velocity.Length == 1)
            return [0];

        // W (Q · Q)' − 4 W' (Q · Q) has the sign of the squared-speed derivative.
        var square = SquareNorm(velocity);
        var slope = DifferentiateBernstein(square);
        if (normalizedWeights.Length == 0)
            return slope;
        var weightedSlope = BernsteinPolynomial.Multiply(slope, normalizedWeights);
        var weightSlope = BernsteinPolynomial.Multiply(square, DifferentiateBernstein(normalizedWeights));
        for (var i = 0; i < weightedSlope.Length; i++)
            weightedSlope[i] -= 4 * weightSlope[i];
        return weightedSlope;
    }

    private static (Vector3d[] Numerator, double[] Weights) ReadVelocityNumerator(ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> weights)
    {
        var offsets = new Vector3d[points.Length];
        var scale = 0d;
        for (var i = 1; i < offsets.Length; i++)
        {
            offsets[i] = points[i].OffsetFrom(points[0]);
            scale = Math.Max(scale, offsets[i].MaximumMagnitude);
        }
        if (!double.IsFinite(scale))
            throw new ArithmeticException("The span offsets exceed the finite range.");
        if (scale == 0)
            return ([default], []);
        for (var i = 1; i < offsets.Length; i++)
            offsets[i] = offsets[i].Divide(scale);

        // The velocity numerator Q shares one scale across its Cartesian components.
        var degree = offsets.Length - 1;
        var velocity = new Vector3d[degree];
        var normalizedWeights = weights.IsEmpty || weights.IndexOfAnyExcept(weights[0]) < 0 ? [] : weights.ToArray();
        if (normalizedWeights.Length != 0)
        {
            var maximum = MaximumControlMagnitude(normalizedWeights);
            for (var i = 0; i < offsets.Length; i++)
            {
                normalizedWeights[i] /= maximum;
                if (normalizedWeights[i] == 0)
                    throw new ArithmeticException("The normalized span weight cannot be represented.");
                offsets[i] = offsets[i].Scale(normalizedWeights[i]);
            }
        }
        for (var i = 0; i < velocity.Length; i++)
            velocity[i] = offsets[i + 1].Subtract(offsets[i]);
        if (normalizedWeights.Length != 0)
            velocity = RationalVelocity(offsets, normalizedWeights, velocity, new double[degree]);
        var velocityScale = 0d;
        foreach (var value in velocity)
            velocityScale = Math.Max(velocityScale, value.MaximumMagnitude);
        if (velocityScale == 0)
            return ([default], []);
        for (var i = 0; i < velocity.Length; i++)
            velocity[i] = velocity[i].Divide(velocityScale);
        return (velocity, normalizedWeights);
    }

    private static double[] SquareNorm(Vector3d[] values) =>
        SquareNorm(Array.ConvertAll(values, value => value.X), Array.ConvertAll(values, value => value.Y),
            Array.ConvertAll(values, value => value.Z));

    private static double[] SquareNorm(double[] x, double[] y, double[] z)
    {
        var square = BernsteinPolynomial.Multiply(x, x);
        AccumulateComponent(y);
        AccumulateComponent(z);
        return square;

        void AccumulateComponent(double[] component)
        {
            var product = BernsteinPolynomial.Multiply(component, component);
            for (var i = 0; i < square.Length; i++)
                square[i] += product[i];
        }
    }

    private static double[] DifferentiateBernstein(ReadOnlySpan<double> coefficients)
    {
        var derivative = new double[coefficients.Length - 1];
        for (var i = 0; i < derivative.Length; i++)
            derivative[i] = derivative.Length * (coefficients[i + 1] - coefficients[i]);
        return derivative;
    }

    private double ReadSplineRegularityThreshold(ParameterInterval domain)
    {
        var threshold = GetEdgeControlBounds(domain).Size.Length / domain.Length / 10000;
        return double.IsFinite(threshold) ? threshold : throw new ArithmeticException("The curve tolerance exceeds the finite range.");
    }
}
