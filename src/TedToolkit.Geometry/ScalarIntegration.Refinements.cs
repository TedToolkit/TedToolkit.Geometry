// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmIntegrator::QRomberg and QSimpsons, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class ScalarIntegration
{
    private const int MaximumRefinements = 20;
    private const int RombergWindow = 4;
    private const int MaximumSubdivisionDepth = 15;

    /// <summary>Integrates a scalar function by Romberg extrapolation with interval subdivision.</summary>
    /// <param name="evaluate">The scalar integrand.</param>
    /// <param name="start">The starting endpoint.</param>
    /// <param name="end">The finishing endpoint. It may be less than <paramref name="start"/>.</param>
    /// <param name="relativeTolerance">The finite positive tolerance used with the native absolute error floor.</param>
    /// <param name="integral">The signed integral on success, or zero on failure.</param>
    /// <returns>The integration outcome.</returns>
    /// <remarks>Evaluator exceptions propagate.</remarks>
    /// <exception cref="ArgumentNullException">The evaluator is null.</exception>
    public static OdeIntegrationStatus IntegrateRomberg(ScalarIntegrand evaluate, double start, double end,
        double relativeTolerance, out double integral)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        if (!double.IsFinite(end - start) || !OdeIntegrator.IsPositiveFinite(relativeTolerance))
        {
            integral = 0.0;
            return OdeIntegrationStatus.InvalidInput;
        }
        return IntegrateRomberg(evaluate, start, end, relativeTolerance, 0, out integral);
    }

    /// <summary>Integrates a scalar function by successive composite Simpson estimates.</summary>
    /// <param name="evaluate">The scalar integrand.</param>
    /// <param name="start">The starting endpoint.</param>
    /// <param name="end">The finishing endpoint. It may be less than <paramref name="start"/>.</param>
    /// <param name="relativeTolerance">The finite positive tolerance applied to the previous estimate.</param>
    /// <param name="integral">The signed integral on success, or zero on failure.</param>
    /// <returns>The integration outcome.</returns>
    /// <remarks>Evaluator exceptions propagate.</remarks>
    /// <exception cref="ArgumentNullException">The evaluator is null.</exception>
    public static OdeIntegrationStatus IntegrateSimpson(ScalarIntegrand evaluate, double start, double end,
        double relativeTolerance, out double integral)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        integral = 0.0;
        if (!double.IsFinite(end - start) || !OdeIntegrator.IsPositiveFinite(relativeTolerance))
            return OdeIntegrationStatus.InvalidInput;

        var rule = new TrapezoidalRefinement(evaluate, start, end);
        var previousTrapezoid = -1e30;
        var previousSimpson = -1e30;
        for (var stage = 1; stage <= MaximumRefinements; stage++)
        {
            var status = rule.Refine(out var trapezoid);
            if (status != OdeIntegrationStatus.Success)
                return status;

            var simpson = (4.0 * trapezoid - previousTrapezoid) / 3.0;
            if (!double.IsFinite(simpson))
                return OdeIntegrationStatus.EvaluationFailed;
            if (Math.Abs(simpson - previousSimpson) < relativeTolerance * Math.Abs(previousSimpson)
                || (simpson == 0.0 && previousSimpson == 0.0 && stage > 6))
            {
                integral = simpson;
                return OdeIntegrationStatus.Success;
            }
            previousSimpson = simpson;
            previousTrapezoid = trapezoid;
        }
        return OdeIntegrationStatus.StepLimitExceeded;
    }

    private static OdeIntegrationStatus IntegrateRomberg(ScalarIntegrand evaluate, double start, double end,
        double tolerance, int depth, out double integral)
    {
        integral = 0.0;
        var rule = new TrapezoidalRefinement(evaluate, start, end);
        Span<double> estimates = stackalloc double[MaximumRefinements];
        Span<double> squaredStepRatios = stackalloc double[MaximumRefinements];
        var ratio = 1.0;
        for (var stage = 0; stage < MaximumRefinements; stage++)
        {
            var status = rule.Refine(out estimates[stage]);
            if (status != OdeIntegrationStatus.Success)
                return status;

            squaredStepRatios[stage] = ratio;
            ratio *= 0.25;
            var windowStart = stage - RombergWindow + 1;
            if (windowStart >= 0)
            {
                if (!PolynomialInterpolation.TryEvaluate(squaredStepRatios.Slice(windowStart, RombergWindow),
                    estimates.Slice(windowStart, RombergWindow), 0.0, out var estimate, out var correction))
                    return OdeIntegrationStatus.EvaluationFailed;
                if (Math.Abs(correction) < OdeIntegrator.EffectiveZero + tolerance * Math.Abs(estimate))
                {
                    integral = estimate;
                    return OdeIntegrationStatus.Success;
                }
            }
            if (stage == 5 && depth < MaximumSubdivisionDepth)
                return IntegrateSubdivisions(evaluate, start, end, tolerance, depth, out integral);
        }
        return OdeIntegrationStatus.StepLimitExceeded;
    }

    private static OdeIntegrationStatus IntegrateSubdivisions(ScalarIntegrand evaluate, double start, double end,
        double tolerance, int depth, out double integral)
    {
        integral = 0.0;
        var midpoint = start + (end - start) / 2.0;
        var status = IntegrateRomberg(evaluate, start, midpoint, tolerance / 2.0, depth + 1, out var left);
        if (status != OdeIntegrationStatus.Success)
            return status;
        status = IntegrateRomberg(evaluate, midpoint, end, tolerance / 2.0, depth + 1, out var right);
        if (status != OdeIntegrationStatus.Success)
            return status;

        var combined = left + right;
        if (!double.IsFinite(combined))
            return OdeIntegrationStatus.EvaluationFailed;
        integral = combined;
        return OdeIntegrationStatus.Success;
    }
}
