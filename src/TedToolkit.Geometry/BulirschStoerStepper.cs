// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmODEIntegrator::BulirschStoerStep, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents an adaptive Bulirsch–Stoer stepper for a system of ordinary differential equations.</summary>
/// <remarks>
/// The stepper reuses workspace and order history across consecutive steps. Use a separate instance
/// for each concurrently advanced system.
/// </remarks>
public sealed class BulirschStoerStepper
{
    private const int MaximumOrder = PolynomialExtrapolator.MaximumOrder;
    private const double ErrorSafety = 0.25;
    private const double ReductionSafety = 0.7;
    private const double MinimumReductionFactor = 1e-5;
    private const double MaximumReductionFactor = 0.7;
    private const double MinimumGrowthScale = 0.1;
    private readonly OdeIntegrator _integrator;
    private readonly PolynomialExtrapolator _extrapolator;
    private readonly double[] _midpointWorkspace;
    private readonly double[] _sequence;
    private readonly double[] _candidate;
    private readonly double[] _correction;
    private readonly double[] _cost = new double[MaximumOrder + 2];
    private readonly double[,] _threshold = new double[MaximumOrder + 1, MaximumOrder + 1];
    private readonly double[] _errors = new double[MaximumOrder + 1];
    private double _tolerance;
    private double _lastEndpoint = double.NaN;
    private double _suggestedStep = double.NaN;
    private int _maximumOrder;
    private int _optimalOrder;

    /// <summary>Creates a stepper for a fixed number of state components.</summary>
    /// <param name="evaluate">The derivative callback, invoked synchronously for each requested sample.</param>
    /// <param name="componentCount">The number of state components, greater than zero.</param>
    /// <exception cref="ArgumentNullException">The evaluator is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The component count is nonpositive.</exception>
    public BulirschStoerStepper(OdeDerivative evaluate, int componentCount)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(componentCount);
        _integrator = new OdeIntegrator(evaluate);
        _extrapolator = new PolynomialExtrapolator(componentCount);
        _midpointWorkspace = new double[checked(3 * componentCount)];
        _sequence = new double[componentCount];
        _candidate = new double[componentCount];
        _correction = new double[componentCount];
    }

    /// <summary>Gets the number of state components advanced by the stepper.</summary>
    public int ComponentCount => _sequence.Length;

    /// <summary>Advances one adaptive step with modified midpoint samples and polynomial extrapolation.</summary>
    /// <param name="parameter">The starting parameter, advanced by the accepted step on success.</param>
    /// <param name="state">The current state, replaced by its advanced value on success.</param>
    /// <param name="derivative">The precomputed derivative at the starting parameter.</param>
    /// <param name="scale">One finite nonzero error scale per component.</param>
    /// <param name="attemptedStep">The first signed step size to try.</param>
    /// <param name="relativeTolerance">The finite positive tolerance applied to the scaled error.</param>
    /// <param name="acceptedStep">The accepted signed step, or zero on failure.</param>
    /// <param name="nextStep">The suggested signed step for continuing, or zero on failure.</param>
    /// <returns>The step outcome.</returns>
    /// <remarks>
    /// Evaluator exceptions propagate. The state and parameter are preserved on failure.
    /// Passing the previous endpoint, suggested step, and tolerance continues the order history.
    /// </remarks>
    public OdeIntegrationStatus Step(ref double parameter, Span<double> state, ReadOnlySpan<double> derivative,
        ReadOnlySpan<double> scale, double attemptedStep, double relativeTolerance, out double acceptedStep, out double nextStep)
    {
        acceptedStep = nextStep = 0.0;
        if (state.Length != ComponentCount || scale.Length != ComponentCount || !OdeIntegrator.AllFinite(scale)
            || !OdeIntegrator.IsValidStep(parameter, attemptedStep, state, derivative)
            || !OdeIntegrator.IsPositiveFinite(relativeTolerance))
            return OdeIntegrationStatus.InvalidInput;
        foreach (var value in scale)
        {
            if (value == 0.0)
                return OdeIntegrationStatus.InvalidInput;
        }

        if (relativeTolerance != _tolerance)
            Configure(relativeTolerance);
        var first = parameter != _lastEndpoint || attemptedStep != _suggestedStep;
        var optimal = first ? _maximumOrder : _optimalOrder;
        var step = attemptedStep;
        var reduced = false;
        while (true)
        {
            var endpoint = parameter + step;
            if (endpoint == parameter || !double.IsFinite(endpoint))
                return OdeIntegrationStatus.StepTooSmall;

            _extrapolator.Reset();
            var reduction = 0.0;
            for (var order = 1; order <= _maximumOrder; order++)
            {
                var substeps = 2 * order;
                var status = _integrator.AdvanceModifiedMidpoint(parameter, step, substeps, state, derivative,
                    _sequence, _midpointWorkspace);
                if (status != OdeIntegrationStatus.Success)
                    return status;

                var spacing = step / substeps;
                var squaredSpacing = spacing * spacing;
                if (squaredSpacing == 0.0)
                    return OdeIntegrationStatus.StepTooSmall;
                if (!double.IsFinite(squaredSpacing))
                    return OdeIntegrationStatus.InvalidInput;
                if (!_extrapolator.TryAppend(squaredSpacing, _sequence, _candidate, _correction))
                    return OdeIntegrationStatus.EvaluationFailed;
                if (order == 1)
                    continue;

                var error = 1e-30;
                for (var i = 0; i < ComponentCount; i++)
                    error = Math.Max(error, Math.Abs(_correction[i] / scale[i]));
                if (relativeTolerance <= error * OdeIntegrator.EffectiveZero)
                    return OdeIntegrationStatus.InvalidInput;
                error /= relativeTolerance;

                var previousOrder = order - 1;
                var errorFactor = Math.Pow(error / ErrorSafety, 1.0 / (2 * previousOrder + 1));
                _errors[previousOrder] = errorFactor;
                if (!first && order < optimal - 1)
                    continue;

                if (error < 1.0)
                {
                    SelectNextStep(order, ref optimal, step, reduced, out nextStep);
                    acceptedStep = step;
                    parameter = endpoint;
                    _candidate.AsSpan().CopyTo(state);
                    _lastEndpoint = endpoint;
                    _suggestedStep = nextStep;
                    _optimalOrder = optimal;
                    return OdeIntegrationStatus.Success;
                }

                if (TryGetReduction(order, optimal, previousOrder, errorFactor, out reduction))
                    break;
            }
            step *= Math.Clamp(reduction, MinimumReductionFactor, MaximumReductionFactor);
            reduced = true;
        }
    }

    private void Configure(double relativeTolerance)
    {
        _tolerance = relativeTolerance;
        _lastEndpoint = _suggestedStep = double.NaN;
        var tolerance = ErrorSafety * relativeTolerance;
        _cost[1] = 3.0;
        for (var order = 1; order <= MaximumOrder; order++)
            _cost[order + 1] = _cost[order] + 2 * (order + 1);
        for (var target = 2; target <= MaximumOrder; target++)
        for (var order = 1; order < target; order++)
        {
            var exponent = (_cost[order + 1] - _cost[target + 1]) /
                ((_cost[target + 1] - _cost[1] + 1.0) * (2 * order + 1));
            _threshold[order, target] = Math.Pow(tolerance, exponent);
        }

        var maximum = 2;
        while (maximum < MaximumOrder && _cost[maximum + 1] <= _cost[maximum] * _threshold[maximum - 1, maximum])
            maximum++;
        _maximumOrder = maximum;
    }

    private bool TryGetReduction(int order, int optimal, int previousOrder, double errorFactor, out double reduction)
    {
        if (order == _maximumOrder || order == optimal + 1)
        {
            reduction = ReductionSafety / errorFactor;
            return true;
        }
        if (order == optimal && _threshold[optimal - 1, optimal] < errorFactor)
        {
            reduction = 1.0 / errorFactor;
            return true;
        }
        if (optimal == _maximumOrder && _threshold[previousOrder, _maximumOrder - 1] < errorFactor)
        {
            reduction = _threshold[previousOrder, _maximumOrder - 1] * ReductionSafety / errorFactor;
            return true;
        }
        if (_threshold[previousOrder, optimal] < errorFactor)
        {
            reduction = _threshold[previousOrder, optimal - 1] / errorFactor;
            return true;
        }
        reduction = 0.0;
        return false;
    }

    private void SelectNextStep(int order, ref int optimal, double step, bool reduced, out double nextStep)
    {
        var leastWork = double.PositiveInfinity;
        var scale = 0.0;
        for (var i = 1; i < order; i++)
        {
            var factor = Math.Max(_errors[i], MinimumGrowthScale);
            var work = factor * _cost[i + 1];
            if (work < leastWork)
            {
                scale = factor;
                leastWork = work;
                optimal = i + 1;
            }
        }

        nextStep = step / scale;
        if (optimal >= order && optimal != _maximumOrder && !reduced)
        {
            var factor = Math.Max(scale / _threshold[optimal - 1, optimal], MinimumGrowthScale);
            if (_cost[optimal + 1] * factor <= leastWork)
            {
                nextStep = step / factor;
                optimal++;
            }
        }
    }
}
