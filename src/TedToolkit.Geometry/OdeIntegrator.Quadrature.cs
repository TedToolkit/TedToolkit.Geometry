// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts integrate_scalar and quadrature_estimate in mass/integrator.rs.

namespace TedToolkit.Geometry;

public sealed partial class OdeIntegrator
{
    private const double FifthOrderErrorOnMonomial = -1d / 960;

    // mass/integrator.rs::integrate_scalar followed by OdeIntegrator::integrate.
    internal static bool ScalarIntervalReturnsZero(double start, double end)
    {
        var width = end - start;
        return Math.Abs(width) < EffectiveZero || AreSame(start, end) || AreSame(width / 10, EffectiveZero);
    }

    private static ReadOnlySpan<double> QuadratureErrorWeights =>
    [
        FifthOrderErrorOnMonomial * (-2000d / 63), FifthOrderErrorOnMonomial * (6250d / 27),
        FifthOrderErrorOnMonomial * (-400_000d / 1449), FifthOrderErrorOnMonomial * (12500d / 99),
        FifthOrderErrorOnMonomial * (250d / 7), FifthOrderErrorOnMonomial * (-4_096_000d / 47817),
    ];

    /// <summary>Integrates a scalar function over an oriented interval.</summary>
    /// <param name="start">The finite initial parameter.</param>
    /// <param name="end">The finite final parameter.</param>
    /// <param name="relativeTolerance">The finite positive tolerance applied to the quadrature error.</param>
    /// <param name="evaluate">The integrand, evaluated synchronously.</param>
    /// <param name="cancellationToken">Cancels evaluation and refinement.</param>
    /// <returns>The signed integral. An interval shorter than 1e-12 returns zero without evaluating the function.</returns>
    /// <exception cref="ArgumentNullException">The integrand is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or the tolerance of a nondegenerate interval is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluation is nonfinite or the integration cannot meet its accuracy.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static double IntegrateScalar(double start, double end, double relativeTolerance, Func<double, double> evaluate,
        CancellationToken cancellationToken = default) =>
        IntegrateScalar(start, end, relativeTolerance, evaluate, null, null, cancellationToken);

    /// <summary>Integrates a scalar function using optional bounds for sample rounding and error per unit of parameter.</summary>
    /// <param name="start">The finite initial parameter.</param>
    /// <param name="end">The finite final parameter.</param>
    /// <param name="relativeTolerance">The finite positive tolerance applied to the quadrature error.</param>
    /// <param name="evaluate">The integrand, evaluated synchronously.</param>
    /// <param name="sampleRounding">A finite nonnegative absolute bound on the error of each sample, if known.</param>
    /// <param name="errorScaleRate">A finite nonnegative estimate of integral size per unit of parameter, if known.</param>
    /// <param name="cancellationToken">Cancels evaluation and refinement.</param>
    /// <returns>The signed integral. An interval shorter than 1e-12 returns zero without sampling.</returns>
    /// <exception cref="ArgumentNullException">The integrand is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or one of the integration controls is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluation is nonfinite or the integration cannot meet its accuracy.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static double IntegrateScalar(double start, double end, double relativeTolerance, Func<double, double> evaluate,
        double? sampleRounding, double? errorScaleRate,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        cancellationToken.ThrowIfCancellationRequested();
        var width = end - start;
        if (!double.IsFinite(width))
            throw new ArgumentOutOfRangeException(nameof(end));
        if (Math.Abs(width) < EffectiveZero)
            return 0;
        if (!IsPositiveFinite(relativeTolerance))
            throw new ArgumentOutOfRangeException(nameof(relativeTolerance));
        if (sampleRounding is { } rounding && (!double.IsFinite(rounding) || rounding < 0))
            throw new ArgumentOutOfRangeException(nameof(sampleRounding));
        if (errorScaleRate is { } rate && (!double.IsFinite(rate) || rate < 0))
            throw new ArgumentOutOfRangeException(nameof(errorScaleRate));

        var integrator = new OdeIntegrator(EvaluateDerivative);
        Span<double> result = stackalloc double[] { 0 };
        ReadOnlySpan<double> bounds = sampleRounding.HasValue ? stackalloc double[] { sampleRounding.Value } : default;
        var status = integrator.IntegrateFromZero(result, start, end,
            new(relativeTolerance, width / 10, width / 100_000_000, quadrature: true, sampleRounding: bounds,
                errorScaleRate: errorScaleRate), out _);
        if (status != OdeIntegrationStatus.Success)
            throw new ArithmeticException($"Scalar quadrature failed with status {status}.");
        return result[0];

        bool EvaluateDerivative(double parameter, ReadOnlySpan<double> _, Span<double> derivative)
        {
            cancellationToken.ThrowIfCancellationRequested();
            derivative[0] = evaluate(parameter);
            return true;
        }
    }

    private static double WeightedError(ReadOnlySpan<double> weights, double step, ReadOnlySpan<double> samples)
    {
        var sum = 0d;
        for (var i = 0; i < weights.Length; i++)
            sum += weights[i] * samples[i];
        return step * sum;
    }

    private static double EstimateRounding(ReadOnlySpan<double> weights, double step, double delta, ReadOnlySpan<double> samples)
    {
        // The absolute part comes from the caller. The relative part covers the sample
        // and weighted-sum roundings, including rounding while constructing this bound.
        var relative = CertifiedGeometry.Gamma(11);
        var sum = 0d;
        for (var i = 0; i < weights.Length; i++)
        {
            if (weights[i] != 0)
                sum += Math.Abs(weights[i]) * (delta + relative * Math.Abs(samples[i]));
        }
        return (1 + CertifiedGeometry.Gamma(16)) * (Math.Abs(step) * sum);
    }
}
