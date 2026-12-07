// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from smgu_EvaluateCurveContinuity in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The highest matching order at a curve join.</summary>
public enum CurveContinuityOrder
{
    /// <summary>The two positions differ.</summary>
    Discontinuous,
    /// <summary>The positions match.</summary>
    Position,
    /// <summary>The first-order data match.</summary>
    First,
    /// <summary>The data through second order match.</summary>
    Second,
    /// <summary>The data through third order match.</summary>
    Third,
}

/// <summary>The parametric and geometric continuity of two ordered evaluations at a join.</summary>
/// <param name="Parametric">Continuity of the derivatives in the supplied parameters.</param>
/// <param name="Geometric">Continuity allowing an orientation-preserving change of parameter.</param>
public readonly partial record struct CurveContinuity(CurveContinuityOrder Parametric, CurveContinuityOrder Geometric)
{
    private const double ParameterTolerance = 1e-6;
    private const double CurvatureTolerance = 1e-7;

    /// <summary>Compares the positions and available derivatives of two curves oriented through a join.</summary>
    /// <param name="first">The first evaluation.</param>
    /// <param name="second">The second evaluation.</param>
    /// <param name="continuity">The highest qualifying parametric and geometric orders.</param>
    /// <param name="angleToleranceRadians">The angular tolerance for tangent and principal normal comparisons.</param>
    /// <returns>False for non-finite data, an invalid angle tolerance, or a non-finite intermediate result.</returns>
    /// <remarks>Third-order comparison requires a third derivative on both sides. A stationary sample can match in position.</remarks>
    public static bool TryCompare(CurveDerivatives3d first, CurveDerivatives3d second, out CurveContinuity continuity,
        double angleToleranceRadians = Math.PI / 360)
    {
        continuity = default;
        if (!double.IsFinite(angleToleranceRadians) || angleToleranceRadians < 0 || angleToleranceRadians > Math.PI ||
            !IsFinite(first) || !IsFinite(second))
            return false;

        var positionTolerance = Line3d.EffectiveZero * (1 + Math.Max(first.Position.MaximumMagnitude, second.Position.MaximumMagnitude));
        if (first.Position.OffsetFrom(second.Position).Length > positionTolerance)
            return true;

        var parametric = CurveContinuityOrder.Position;
        var geometric = CurveContinuityOrder.Position;
        continuity = new(parametric, geometric);
        if (!first.FirstDerivative.TryNormalizeDirection(out var firstTangent) ||
            !second.FirstDerivative.TryNormalizeDirection(out var secondTangent))
            return true;

        if (firstTangent.Dot(secondTangent) <= 0 || AngleBetween(firstTangent, secondTangent) > angleToleranceRadians)
            return true;

        geometric = CurveContinuityOrder.First;
        var firstTolerance = Tolerance(first.FirstDerivative, second.FirstDerivative);
        if (first.FirstDerivative.Subtract(second.FirstDerivative).Length < firstTolerance)
            parametric = CurveContinuityOrder.First;

        if (!(first with { ThirdDerivative = null }).TryGetFrenetFrame(out var firstFrame) ||
            !(second with { ThirdDerivative = null }).TryGetFrenetFrame(out var secondFrame))
        {
            continuity = default;
            return false;
        }

        if (Math.Abs(firstFrame.Curvature - secondFrame.Curvature) >= CurvatureTolerance ||
            (firstFrame.Normal is { } firstNormal && secondFrame.Normal is { } secondNormal &&
            AngleBetween(firstNormal, secondNormal) > angleToleranceRadians))
        {
            continuity = new(parametric, geometric);
            return true;
        }

        geometric = CurveContinuityOrder.Second;
        var secondTolerance = Tolerance(first.SecondDerivative, second.SecondDerivative);
        if (parametric == CurveContinuityOrder.First && first.SecondDerivative.Subtract(second.SecondDerivative).Length < secondTolerance)
            parametric = CurveContinuityOrder.Second;

        if (first.ThirdDerivative is { } firstThird && second.ThirdDerivative is { } secondThird)
        {
            var thirdTolerance = Tolerance(firstThird, secondThird);
            var testTolerance = Math.Max(thirdTolerance, Math.Max(firstTolerance, secondTolerance));
            if (!TryCompareThirdOrder(first, second, firstThird, secondThird, secondFrame, testTolerance, out var matched))
            {
                continuity = default;
                return false;
            }

            if (matched)
            {
                geometric = CurveContinuityOrder.Third;
                if (parametric == CurveContinuityOrder.Second && firstThird.Subtract(secondThird).Length < thirdTolerance)
                    parametric = CurveContinuityOrder.Third;
            }
        }

        continuity = new(parametric, geometric);
        return true;
    }

    private static bool TryCompareThirdOrder(CurveDerivatives3d first, CurveDerivatives3d second,
        Vector3d firstThird, Vector3d secondThird, FrenetFrame3d secondFrame,
        double tolerance, out bool matched)
    {
        matched = false;
        var tangent = secondFrame.Tangent;
        var projectedSpeed = first.FirstDerivative.Dot(tangent);
        var a1 = projectedSpeed / secondFrame.Speed;
        var a1Squared = a1 * a1;
        var firstGap = first.FirstDerivative.Subtract(tangent.Scale(projectedSpeed)).Length;
        var secondTarget = first.SecondDerivative.Subtract(ScaleTerm(second.SecondDerivative, a1Squared));
        var projection = secondTarget.Dot(tangent);
        var a2 = projection / secondFrame.Speed;
        var secondGap = secondTarget.Subtract(tangent.Scale(projection)).Length;

        // The third derivative of a composition leaves a free term along the second tangent.
        var target = firstThird.Subtract(ScaleTerm(secondThird, a1Squared * a1))
            .Subtract(ScaleTerm(second.SecondDerivative, 3 * a1 * a2));
        var residual = target.Subtract(tangent.Scale(target.Dot(tangent))).Length;
        if (!double.IsFinite(firstGap) || !double.IsFinite(secondGap) || !double.IsFinite(residual))
            return false;

        matched = residual <= Math.Max(tolerance, Math.Max(firstGap, secondGap));
        return true;
    }

    private static bool IsFinite(CurveDerivatives3d derivatives) =>
        derivatives.Position.IsFinite && derivatives.FirstDerivative.IsFinite && derivatives.SecondDerivative.IsFinite &&
        derivatives.ThirdDerivative is not { IsFinite: false };

    private static double Tolerance(Vector3d first, Vector3d second) =>
        ParameterTolerance * (1 + Math.Max(first.MaximumMagnitude, second.MaximumMagnitude));

    private static Vector3d ScaleTerm(Vector3d derivative, double coefficient) =>
        derivative == default ? default : derivative.Scale(coefficient);

    private static double AngleBetween(Vector3d first, Vector3d second) =>
        Math.Atan2(first.Cross(second).Length, first.Dot(second));
}
