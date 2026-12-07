// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts crv_speed_bound and crv_accel_bound in nurbs/nurbs_crv.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Bounds the speed and, when the tangent is continuous, the acceleration over a spline interval.</summary>
    /// <param name="interval">A finite closed interval inside the active domain.</param>
    /// <param name="maximumSpeed">The outward upper bound on the norm of the first derivative on success.</param>
    /// <param name="maximumAcceleration">The outward upper bound on the norm of the second derivative, when available.</param>
    /// <returns>Whether this continuous clamped spline has a finite speed bound on the interval.</returns>
    /// <remarks>At an internal knot of multiplicity at least the degree, the acceleration bound is omitted.
    /// The speed bound includes both one-sided derivatives at knots meeting the interval.</remarks>
    public bool TryGetDerivativeBounds(ParameterInterval interval, out double maximumSpeed, out double? maximumAcceleration)
    {
        maximumSpeed = 0;
        maximumAcceleration = null;
        if (!IsClamped || !(DomainStart <= interval.Min && interval.Min <= interval.Max && interval.Max <= DomainEnd))
            return false;

        var continuousTangent = true;
        for (var knot = Degree + 1; knot < _controlPoints.Length; knot++)
        {
            var parameter = _knots[knot];
            if (parameter == _knots[knot - Degree])
                return false;
            if (interval.Min < parameter && parameter < interval.Max && parameter == _knots[knot - Degree + 1])
                continuousTangent = false;
        }

        var rational = _weights.Length != 0;
        var count = Degree + 1;
        Span<RoundedSplineControl> controls = count <= 64 ? stackalloc RoundedSplineControl[count] : new RoundedSplineControl[count];
        var speed = 0d;
        var acceleration = 0d;
        var firstSpan = SplineBasis.FindSpan(_knots, Degree, interval.Min, SplineKnotSide.Left);
        for (var span = firstSpan; span < _controlPoints.Length && _knots[span] <= interval.Max; span++)
        {
            var left = _knots[span];
            var right = _knots[span + 1];
            if (left == right)
                continue;

            var first = span - Degree;
            var origin = new RoundedVector3d(_controlPoints[first]);
            var reach = 0d;
            var minimumWeight = 1d;
            if (rational)
                minimumWeight = double.PositiveInfinity;
            for (var i = 0; i < count; i++)
            {
                var position = new RoundedVector3d(_controlPoints[first + i]);
                var weight = rational ? _weights[first + i] : 1;
                minimumWeight = Math.Min(minimumWeight, weight);
                if (rational)
                {
                    position = new(position.X.TightSubtract(origin.X), position.Y.TightSubtract(origin.Y), position.Z.TightSubtract(origin.Z));
                    reach = Math.Max(reach, position.ScaledLength().High);
                    position = new(position.X.TightMultiply(weight), position.Y.TightMultiply(weight), position.Z.TightMultiply(weight));
                }
                controls[i] = new(position.X, position.Y, position.Z, weight);
            }

            var (firstSpatial, firstWeight) = Differentiate(controls, first, 1);
            var spanSpeed = ((Interval)firstSpatial + (Interval)firstWeight * reach).TightDivide(minimumWeight).High;
            if (!double.IsFinite(spanSpeed))
                return false;
            speed = Math.Max(speed, spanSpeed);

            if (!continuousTangent || (interval.Min != interval.Max && (interval.Min >= right || interval.Max <= left)))
                continue;
            var (secondSpatial, secondWeight) = Differentiate(controls[..Degree], first, 2);
            var spanAcceleration = ((Interval)secondSpatial + (Interval)2 * firstWeight * spanSpeed +
                (Interval)secondWeight * reach).TightDivide(minimumWeight).High;
            continuousTangent &= double.IsFinite(spanAcceleration);
            acceleration = Math.Max(acceleration, spanAcceleration);
        }

        maximumSpeed = speed;
        maximumAcceleration = continuousTangent ? acceleration : null;
        return true;
    }

    private (double Spatial, double Weight) Differentiate(Span<RoundedSplineControl> controls, int first, int order)
    {
        var spatial = 0d;
        var weight = 0d;
        for (var i = 0; i < controls.Length - 1; i++)
        {
            var width = ((Interval)_knots[first + i + Degree + 1]).TightSubtract(_knots[first + i + order]);
            var factor = ((Interval)(Degree - order + 1)).TightDivide(width);
            var a = controls[i];
            var b = controls[i + 1];
            var derivative = new RoundedSplineControl(b.X.TightSubtract(a.X).TightMultiply(factor),
                b.Y.TightSubtract(a.Y).TightMultiply(factor), b.Z.TightSubtract(a.Z).TightMultiply(factor),
                b.Weight.TightSubtract(a.Weight).TightMultiply(factor));
            controls[i] = derivative;
            spatial = Math.Max(spatial, new RoundedVector3d(derivative.X, derivative.Y, derivative.Z).ScaledLength().High);
            weight = Math.Max(weight, derivative.Weight.Magnitude);
        }
        return (spatial, weight);
    }
}
