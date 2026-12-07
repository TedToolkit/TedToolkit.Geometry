// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmIntegrator::IntegrateIt and SmODEEval in SmIntegrator.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Evaluates a scalar integrand at a parameter value.</summary>
/// <param name="parameter">The evaluation parameter.</param>
/// <param name="value">The evaluated value on success.</param>
/// <returns>Whether the integrand could be evaluated.</returns>
public delegate bool ScalarIntegrand(double parameter, out double value);

/// <summary>Provides adaptive integration of a scalar function over an oriented interval.</summary>
public static partial class ScalarIntegration
{
    /// <summary>Integrates a function using the adaptive Cash–Karp method.</summary>
    /// <param name="evaluate">The scalar integrand.</param>
    /// <param name="start">The lower integration limit in the direction of integration.</param>
    /// <param name="end">The upper integration limit in the direction of integration.</param>
    /// <param name="relativeTolerance">The finite positive tolerance applied to the scaled error.</param>
    /// <param name="integral">The signed integral on success, or zero on failure.</param>
    /// <returns>The integration outcome.</returns>
    /// <remarks>Effectively zero intervals produce zero without sampling the integrand. Evaluator exceptions propagate.</remarks>
    /// <exception cref="ArgumentNullException">The evaluator is null.</exception>
    public static OdeIntegrationStatus Integrate(ScalarIntegrand evaluate, double start, double end,
        double relativeTolerance, out double integral)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        integral = 0.0;
        var width = end - start;
        if (!double.IsFinite(width) || !(relativeTolerance > 0.0) || !double.IsFinite(relativeTolerance))
            return OdeIntegrationStatus.InvalidInput;
        if (Math.Abs(width) < OdeIntegrator.EffectiveZero)
            return OdeIntegrationStatus.Success;

        var solver = new OdeIntegrator(EvaluateDerivative);
        Span<double> solution = stackalloc double[] { 0.0 };
        var status = solver.IntegrateFromZero(solution, start, end, relativeTolerance,
            width / 10.0, width / 100_000_000.0, out _);
        if (status == OdeIntegrationStatus.Success)
            integral = solution[0];
        return status;

        bool EvaluateDerivative(double parameter, ReadOnlySpan<double> _, Span<double> derivative) =>
            evaluate(parameter, out derivative[0]);
    }
}
