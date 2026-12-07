// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's eval/plan/differential.rs.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceEvaluationPlan
{
    /// <summary>Evaluates the point and all Cartesian partial derivatives through second order.</summary>
    /// <param name="parameters">A finite pair in the <see cref="Evaluator"/> chart.</param>
    /// <param name="derivatives">The evaluated point and partials on success, or the default value.</param>
    /// <returns>True when the requested point and all derivatives are finite.</returns>
    /// <remarks>Closed axes wrap. Open spline axes and revolution profiles with boundary continuation enabled use their end spans.</remarks>
    public bool TryEvaluateSecondDerivatives(Point2d parameters, out SurfaceDerivatives3d derivatives)
    {
        derivatives = default;
        if (!parameters.IsFinite)
            return false;
        try
        {
            var sample = Evaluator switch
            {
                PeriodicSplineSurface3d spline => spline.EvaluateSecondPartials(parameters),
                PlacedRevolutionSurface3d revolution => revolution.EvaluateJet(parameters.X, parameters.Y, continueEndSpans: true),
                _ => SurfaceDifferentials.EvaluateJet(Evaluator, parameters),
            };
            if (!sample.Position.IsFinite || !sample.DerivativeU.IsFinite || !sample.DerivativeV.IsFinite ||
                !sample.DerivativeUU.IsFinite || !sample.DerivativeUV.IsFinite || !sample.DerivativeVV.IsFinite)
                return false;
            derivatives = sample;
            return true;
        }
        catch (Exception exception) when (exception is ArgumentOutOfRangeException or ArithmeticException)
        {
            return false;
        }
    }
}
