// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bounded evaluation of chart curves in eval/geometry.rs::Curve2::eval.

namespace TedToolkit.Geometry;

/// <summary>Queries planar curves and surface trims.</summary>
public static class Curve2dEvaluation
{
    /// <summary>Evaluates a finite point within the expanded knot range of a spline or the domain of another planar curve.</summary>
    /// <param name="curve">The planar curve or surface trim.</param>
    /// <param name="parameter">The parameter to evaluate.</param>
    /// <param name="point">The finite point on success, or the default value on failure.</param>
    /// <param name="side">The limit to use at an interior joint. The default is the right-hand limit.</param>
    /// <returns>True when the requested point can be evaluated in finite coordinates.</returns>
    /// <remarks>Unclamped splines continue their endpoint spans as far as the first and last stored knots.
    /// The curve's domain properties still describe its active interval.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The knot side is invalid.</exception>
    public static bool TryEvaluate(this ICurve2d curve, double parameter, out Point2d point, SplineKnotSide side = SplineKnotSide.Right)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        point = default;
        if (!double.IsFinite(parameter))
            return false;

        var spline = curve switch
        {
            BSplineCurve2d polynomial => polynomial.EmbeddedCurve,
            HomogeneousBSplineCurve2d rational => rational.EmbeddedCurve,
            _ => null,
        };
        if (spline is not null)
        {
            if (!spline.TryEvaluateWithinKnots(parameter, out var projected, side))
                return false;
            point = new(projected.X, projected.Y);
            return true;
        }

        if (!(parameter >= curve.DomainStart && parameter <= curve.DomainEnd))
            return false;
        try
        {
            var evaluated = curve.Evaluate(parameter, side);
            if (!(double.IsFinite(evaluated.X) && double.IsFinite(evaluated.Y)))
                return false;
            point = evaluated;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
