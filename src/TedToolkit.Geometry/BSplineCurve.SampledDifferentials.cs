// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/crv_adv/p1.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Samples the second derivative norm at degree plus one equally spaced parameters per nonempty knot span.</summary>
    /// <returns>The largest sampled norm, with shared interior knots sampled from the lower-parameter span.</returns>
    /// <remarks>Use <see cref="TryGetDerivativeBounds"/> when the operation requires an upper enclosure over the entire interval.</remarks>
    /// <exception cref="ArithmeticException">A derivative or norm exceeds the finite range.</exception>
    public double SampleMaximumSecondDerivative()
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        var maximum = 0d;
        for (var span = Degree; span < _controlPoints.Length; span++)
        {
            var lower = _knots[span];
            var upper = _knots[span + 1];
            if (lower == upper)
                continue;
            for (var i = lower == DomainStart ? 0 : 1; i <= Degree; i++)
            {
                var parameter = double.Lerp(lower, upper, i / (double)Degree);
                var side = parameter == lower ? SplineKnotSide.Right : SplineKnotSide.Left;
                EvaluateDerivatives(parameter, derivatives, side);
                maximum = Math.Max(maximum, derivatives[1].Length);
            }
        }
        return double.IsFinite(maximum) ? maximum : throw new ArithmeticException("The sampled second derivative norm exceeds the finite range.");
    }

    /// <summary>Evaluates the first two derivatives of the planar offset at the selected parameter.</summary>
    /// <param name="parameter">A finite parameter in the closed active domain.</param>
    /// <param name="distance">A finite signed model distance along the plane normal crossed with the unit tangent.</param>
    /// <param name="planeNormal">A finite nonzero normal to the curve's plane. Its length does not affect the result.</param>
    /// <param name="first">The first derivative of the offset on success.</param>
    /// <param name="second">The second derivative of the offset on success.</param>
    /// <param name="side">The side to evaluate at an interior knot.</param>
    /// <returns>True when the tangent is regular and both results are finite.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter, distance, or side is invalid.</exception>
    /// <exception cref="ArgumentException">The plane normal is zero or nonfinite.</exception>
    public bool TryEvaluatePlanarOffsetDerivatives(double parameter, double distance, Vector3d planeNormal,
        out Vector3d first, out Vector3d second, SplineKnotSide side = SplineKnotSide.Right)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!planeNormal.TryNormalizeDirection(out var normal))
            throw new ArgumentException("A finite plane normal is required.", nameof(planeNormal));

        first = second = default;
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        try
        {
            EvaluateDerivatives(parameter, derivatives, side);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        var tangent = ScaledVector3d.From(derivatives[0]);
        if (tangent.IsZero)
            return false;

        var acceleration = ScaledVector3d.From(derivatives[1]);
        var jerk = ScaledVector3d.From(derivatives[2]);
        var axis = ScaledVector3d.From(normal);
        var speedSquared = tangent.Dot(tangent);
        var speedCubed = speedSquared.Multiply(speedSquared.SquareRoot());
        // The oriented curvature and its parameter derivative stay signed through an inflection.
        var curvature = tangent.Cross(acceleration).Dot(axis).Divide(speedCubed);
        var correction = ScaledNumber.From(3).Multiply(tangent.Dot(acceleration)).Divide(speedSquared);
        var curvatureRate = tangent.Cross(jerk).Dot(axis).Divide(speedCubed).Subtract(curvature.Multiply(correction));
        var shift = ScaledNumber.From(distance);
        var tangentFactor = ScaledNumber.From(1).Subtract(shift.Multiply(curvature));
        var a = tangent.Scale(tangentFactor).ToVector();
        var b = acceleration.Scale(tangentFactor).Subtract(tangent.Scale(shift.Multiply(curvatureRate))).ToVector();
        if (!a.IsFinite || !b.IsFinite)
            return false;
        (first, second) = (a, b);
        return true;
    }
}
