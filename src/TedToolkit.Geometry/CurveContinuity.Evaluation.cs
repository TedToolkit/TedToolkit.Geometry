// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmCurve::EvaluateContinuity and SmApiEvaluateContinuity, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct CurveContinuity
{
    /// <summary>Classifies continuity at a parameter by evaluating the right and left limits of the curve.</summary>
    /// <param name="curve">The curve to evaluate.</param>
    /// <param name="parameter">A finite parameter in its natural domain.</param>
    /// <param name="angleToleranceRadians">The angular tolerance for tangent and principal normal comparisons, from zero to π.</param>
    /// <remarks>At a domain endpoint both evaluations use the in-domain limit. Use the two-curve overload at a closed seam.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or angle tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The evaluations cannot be classified with finite arithmetic.</exception>
    public static CurveContinuity Evaluate(ICurve3d curve, double parameter, double angleToleranceRadians = Math.PI / 360)
    {
        ArgumentNullException.ThrowIfNull(curve);
        CheckParameter(curve, parameter, nameof(parameter));
        CheckAngleTolerance(angleToleranceRadians);
        var right = curve.EvaluateJet(parameter, SplineKnotSide.Right);
        var left = curve.EvaluateJet(parameter, SplineKnotSide.Left);
        return CompareEvaluations(right, left, angleToleranceRadians);
    }

    /// <summary>Classifies continuity between specified one-sided evaluations, such as a join or closed seam.</summary>
    /// <param name="first">The first curve in traversal order.</param>
    /// <param name="firstParameter">A finite parameter in the first curve's natural domain.</param>
    /// <param name="firstSide">The side to sample on the first curve.</param>
    /// <param name="second">The second curve in traversal order.</param>
    /// <param name="secondParameter">A finite parameter in the second curve's natural domain.</param>
    /// <param name="secondSide">The side to sample on the second curve.</param>
    /// <param name="angleToleranceRadians">The angular tolerance for tangent and principal normal comparisons, from zero to π.</param>
    /// <returns>The continuity orders and both evaluated jets.</returns>
    /// <remarks>Derivatives retain the orientation of each curve's parameter. An evaluator exception propagates to the caller.</remarks>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, side, or angle tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The evaluations cannot be classified with finite arithmetic.</exception>
    public static (CurveContinuity Continuity, CurveDerivatives3d First, CurveDerivatives3d Second) Evaluate(
        ICurve3d first, double firstParameter, SplineKnotSide firstSide,
        ICurve3d second, double secondParameter, SplineKnotSide secondSide, double angleToleranceRadians = Math.PI / 360)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        CheckParameter(first, firstParameter, nameof(firstParameter));
        CheckParameter(second, secondParameter, nameof(secondParameter));
        CheckSide(firstSide, nameof(firstSide));
        CheckSide(secondSide, nameof(secondSide));
        CheckAngleTolerance(angleToleranceRadians);

        var firstJet = first.EvaluateJet(firstParameter, firstSide);
        var secondJet = second.EvaluateJet(secondParameter, secondSide);
        return (CompareEvaluations(firstJet, secondJet, angleToleranceRadians), firstJet, secondJet);
    }

    private static CurveContinuity CompareEvaluations(CurveDerivatives3d first, CurveDerivatives3d second, double angleToleranceRadians)
    {
        if (!TryCompare(first, second, out var continuity, angleToleranceRadians))
            throw new ArithmeticException("The curve evaluations could not be classified within the finite range.");
        return continuity;
    }

    private static void CheckParameter(ICurve3d curve, double parameter, string argument)
    {
        if (!double.IsFinite(parameter) || !(curve.DomainStart <= parameter && parameter <= curve.DomainEnd))
            throw new ArgumentOutOfRangeException(argument, "The parameter is outside the curve's natural domain.");
    }

    private static void CheckSide(SplineKnotSide side, string argument)
    {
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(argument);
    }

    private static void CheckAngleTolerance(double angleToleranceRadians)
    {
        if (!(0 <= angleToleranceRadians && angleToleranceRadians <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceRadians));
    }
}
