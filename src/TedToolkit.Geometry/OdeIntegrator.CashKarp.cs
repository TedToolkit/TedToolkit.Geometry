// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmODEIntegrator's adaptive and fixed Cash–Karp steps, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class OdeIntegrator
{
    private const double Embedded1 = (37d / 378) - (2825d / 27648);
    private const double Embedded3 = (250d / 621) - (18575d / 48384);
    private const double Embedded4 = (125d / 594) - (13525d / 55296);
    private const double Embedded5 = -277d / 14336;
    private const double Embedded6 = (512d / 1771) - .25;

    private static ReadOnlySpan<double> EmbeddedErrorWeights => [Embedded1, 0, Embedded3, Embedded4, Embedded5, Embedded6];

    /// <summary>Computes a fixed Cash–Karp step and its embedded error estimate.</summary>
    /// <param name="parameter">The starting parameter.</param>
    /// <param name="step">The signed change in the parameter.</param>
    /// <param name="state">The state at the starting parameter.</param>
    /// <param name="derivative">The precomputed derivative at the starting parameter.</param>
    /// <param name="destination">The destination for the fifth-order estimate.</param>
    /// <param name="error">The destination for the fifth-order estimate minus the fourth-order estimate.</param>
    /// <returns>The step outcome.</returns>
    /// <remarks>
    /// Both destinations need space for every component and their written regions must be disjoint.
    /// Each may overlap the inputs. Evaluator exceptions propagate.
    /// </remarks>
    public OdeIntegrationStatus AdvanceCashKarp(double parameter, double step, ReadOnlySpan<double> state,
        ReadOnlySpan<double> derivative, Span<double> destination, Span<double> error)
    {
        var size = state.Length;
        if (destination.Length < size || error.Length < size || destination[..size].Overlaps(error[..size])
            || !IsValidStep(parameter, step, state, derivative))
            return OdeIntegrationStatus.InvalidInput;

        var workspace = new CashKarpWorkspace(size);
        if (!AdvanceCashKarp(workspace, parameter, step, parameter + step, state, derivative))
            return OdeIntegrationStatus.EvaluationFailed;

        workspace.Estimate.CopyTo(destination);
        workspace.Error.CopyTo(error);
        return OdeIntegrationStatus.Success;
    }

    /// <summary>Advances one adaptive Cash–Karp step and suggests the size of the following step.</summary>
    /// <param name="parameter">The starting parameter, advanced by the accepted step on success.</param>
    /// <param name="state">The current state, replaced by the advanced state on success.</param>
    /// <param name="derivative">The precomputed derivative at the starting parameter.</param>
    /// <param name="scale">One error scale per component. Magnitudes below the native floor use that floor.</param>
    /// <param name="attemptedStep">The first signed step size to try.</param>
    /// <param name="relativeTolerance">The finite positive tolerance applied to the scaled error.</param>
    /// <param name="acceptedStep">The accepted signed step, or zero on failure.</param>
    /// <param name="nextStep">The suggested signed step for continuing, or zero on failure.</param>
    /// <returns>The step outcome.</returns>
    /// <remarks>The scales are preserved. Evaluator exceptions propagate.</remarks>
    public OdeIntegrationStatus StepCashKarp(ref double parameter, Span<double> state, ReadOnlySpan<double> derivative,
        ReadOnlySpan<double> scale, double attemptedStep, double relativeTolerance, out double acceptedStep, out double nextStep)
    {
        acceptedStep = nextStep = 0.0;
        if (!IsValidStep(parameter, attemptedStep, state, derivative) || !IsPositiveFinite(relativeTolerance)
            || scale.Length != state.Length || !AllFinite(scale))
            return OdeIntegrationStatus.InvalidInput;

        return StepCashKarp(new CashKarpWorkspace(state.Length), ref parameter, state, derivative, scale,
            attemptedStep, parameter + attemptedStep, new(relativeTolerance, attemptedStep), default,
            out acceptedStep, out nextStep);
    }

    private OdeIntegrationStatus StepCashKarp(CashKarpWorkspace workspace, ref double parameter, Span<double> state,
        ReadOnlySpan<double> derivative, ReadOnlySpan<double> scale, double attemptedStep, double attemptedEnd,
        OdeIntegrationOptions options, Span<double> owed, out double acceptedStep, out double nextStep)
    {
        const double safety = 0.9;
        const double errorGrowthThreshold = 1.89e-4;
        acceptedStep = nextStep = 0.0;
        var step = attemptedStep;
        Span<double> samples = stackalloc double[6];
        for (var retry = 0; retry < 1024; retry++)
        {
            var stepEnd = retry == 0 ? attemptedEnd : parameter + step;
            if (!AdvanceCashKarp(workspace, parameter, step, stepEnd, state, derivative))
                return OdeIntegrationStatus.EvaluationFailed;

            var error = 0d;
            var embeddedError = 0d;
            var errors = workspace.Error;
            for (var i = 0; i < errors.Length; i++)
            {
                var componentScale = Math.Max(Math.Abs(scale[i]), EffectiveZero);
                if (options.ErrorScaleRate is { } rate)
                {
                    var share = Math.Abs(step) * rate + Math.Abs(workspace.Estimate[i] - state[i]);
                    if (!double.IsFinite(share))
                        return OdeIntegrationStatus.EvaluationFailed;
                    componentScale = Math.Max(componentScale, share);
                }

                var embedded = Math.Abs(errors[i]);
                var rounding = 0d;
                if (options.Quadrature || !owed.IsEmpty)
                    workspace.ReadSamples(derivative[i], i, samples);
                if (!owed.IsEmpty)
                    rounding = EstimateRounding(EmbeddedErrorWeights, step, options.SampleRounding[i], samples);
                var ratio = embedded / Math.Max(componentScale, rounding / options.RelativeTolerance);
                embeddedError = Math.Max(embeddedError, ratio);
                var raw = embedded / componentScale;
                if (options.Quadrature)
                {
                    var divided = Math.Abs(WeightedError(QuadratureErrorWeights, step, samples));
                    if (!double.IsFinite(divided))
                        return OdeIntegrationStatus.EvaluationFailed;
                    var dividedRounding = owed.IsEmpty ? 0 :
                        EstimateRounding(QuadratureErrorWeights, step, options.SampleRounding[i], samples);
                    raw = Math.Max(raw, divided / componentScale);
                    ratio = Math.Max(ratio, divided / Math.Max(componentScale, dividedRounding / options.RelativeTolerance));
                    rounding = Math.Max(rounding, dividedRounding);
                }
                if (!owed.IsEmpty)
                {
                    // The discrepancy from the exact samples is at most the rounding bound.
                    // Only components that used the floor owe this extra uncertainty.
                    owed[i] = raw > options.RelativeTolerance ? 2 * rounding : 0;
                }
                error = Math.Max(error, ratio);
            }
            if (options.RelativeTolerance <= embeddedError * EffectiveZero)
                return OdeIntegrationStatus.InvalidInput;

            error /= options.RelativeTolerance;
            if (error <= 1.0)
            {
                nextStep = error > errorGrowthThreshold ? safety * step * Math.Pow(error, -0.2) : 5.0 * step;
                acceptedStep = step;
                parameter = stepEnd;
                workspace.Estimate.CopyTo(state);
                return OdeIntegrationStatus.Success;
            }

            var reducedStep = safety * step * Math.Pow(error, -0.25);
            step = step >= 0.0 ? Math.Max(reducedStep, 0.1 * step) : Math.Min(reducedStep, 0.1 * step);
            if (!double.IsFinite(step) || AreSame(parameter + step, parameter))
                return OdeIntegrationStatus.StepTooSmall;
        }
        return OdeIntegrationStatus.StepLimitExceeded;
    }

    private bool AdvanceCashKarp(CashKarpWorkspace workspace, double parameter, double step, double stepEnd,
        ReadOnlySpan<double> state, ReadOnlySpan<double> derivative)
    {
        var sample = workspace.Sample;
        var k2 = workspace.K2;
        var k3 = workspace.K3;
        var k4 = workspace.K4;
        var k5 = workspace.K5;
        var k6 = workspace.K6;

        for (var i = 0; i < state.Length; i++)
            sample[i] = state[i] + 0.2 * step * derivative[i];
        if (!Evaluate(parameter + 0.2 * step, sample, k2))
            return false;

        for (var i = 0; i < state.Length; i++)
            sample[i] = state[i] + step * (3.0 / 40.0 * derivative[i] + 9.0 / 40.0 * k2[i]);
        if (!Evaluate(parameter + 0.3 * step, sample, k3))
            return false;

        for (var i = 0; i < state.Length; i++)
            sample[i] = state[i] + step * (0.3 * derivative[i] - 0.9 * k2[i] + 1.2 * k3[i]);
        if (!Evaluate(parameter + 0.6 * step, sample, k4))
            return false;

        for (var i = 0; i < state.Length; i++)
            sample[i] = state[i] + step * (-11.0 / 54.0 * derivative[i] + 2.5 * k2[i] - 70.0 / 27.0 * k3[i] + 35.0 / 27.0 * k4[i]);
        if (!Evaluate(stepEnd, sample, k5))
            return false;

        for (var i = 0; i < state.Length; i++)
            sample[i] = state[i] + step * (1631.0 / 55296.0 * derivative[i] + 175.0 / 512.0 * k2[i]
                + 575.0 / 13824.0 * k3[i] + 44275.0 / 110592.0 * k4[i] + 253.0 / 4096.0 * k5[i]);
        if (!Evaluate(parameter + 0.875 * step, sample, k6))
            return false;

        const double c1 = 37.0 / 378.0;
        const double c3 = 250.0 / 621.0;
        const double c4 = 125.0 / 594.0;
        const double c6 = 512.0 / 1771.0;
        var estimate = workspace.Estimate;
        var error = workspace.Error;
        for (var i = 0; i < state.Length; i++)
        {
            estimate[i] = state[i] + step * (c1 * derivative[i] + c3 * k3[i] + c4 * k4[i] + c6 * k6[i]);
            error[i] = step * (Embedded1 * derivative[i] + Embedded3 * k3[i] +
                Embedded4 * k4[i] + Embedded5 * k5[i] + Embedded6 * k6[i]);
        }
        return AllFinite(estimate) && AllFinite(error);
    }

    private sealed class CashKarpWorkspace(int size)
    {
        private readonly double[] _values = new double[checked(8 * size)];

        public Span<double> Sample => _values.AsSpan(0, size);
        public Span<double> K2 => _values.AsSpan(size, size);
        public Span<double> K3 => _values.AsSpan(2 * size, size);
        public Span<double> K4 => _values.AsSpan(3 * size, size);
        public Span<double> K5 => _values.AsSpan(4 * size, size);
        public Span<double> K6 => _values.AsSpan(5 * size, size);
        public Span<double> Estimate => _values.AsSpan(6 * size, size);
        public Span<double> Error => _values.AsSpan(7 * size, size);

        public void ReadSamples(double start, int component, Span<double> samples)
        {
            samples[0] = start;
            samples[1] = K2[component];
            samples[2] = K3[component];
            samples[3] = K4[component];
            samples[4] = K5[component];
            samples[5] = K6[component];
        }
    }
}
