// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmODEIntegrator in SmIntegrator.h and SmIntegrator.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Evaluates the derivatives of the components of an ordinary differential equation.</summary>
/// <param name="parameter">The independent variable.</param>
/// <param name="state">The state at the evaluation point.</param>
/// <param name="derivative">The destination for every component derivative.</param>
/// <returns>Whether all derivatives were evaluated successfully.</returns>
public delegate bool OdeDerivative(double parameter, ReadOnlySpan<double> state, Span<double> derivative);

/// <summary>Represents the outcome of a numerical integration or step.</summary>
public enum OdeIntegrationStatus
{
    /// <summary>The operation completed successfully.</summary>
    Success,

    /// <summary>The arguments or the requested relative accuracy fall outside the supported range.</summary>
    InvalidInput,

    /// <summary>The evaluator declined a sample or a nonfinite value occurred during evaluation.</summary>
    EvaluationFailed,

    /// <summary>Progress requires a step below the permitted resolution.</summary>
    StepTooSmall,

    /// <summary>The solver exhausted its step or refinement limit.</summary>
    StepLimitExceeded,

    /// <summary>The accumulated uncertainty from rounded samples exceeds the requested accuracy.</summary>
    AccuracyUnachievable,
}

/// <summary>Represents the counts of completed adaptive steps.</summary>
/// <param name="WithoutRetry">Steps accepted at the first attempted size.</param>
/// <param name="AfterRetry">Steps accepted after the attempted size was reduced.</param>
public readonly record struct OdeStepCounts(int WithoutRetry, int AfterRetry);

/// <summary>Provides Runge–Kutta steps and adaptive integration with per-operation workspaces.</summary>
public sealed partial class OdeIntegrator
{
    internal const double EffectiveZero = 1e-12;
    private readonly OdeDerivative _evaluate;
    private readonly int _maximumSteps;
    private readonly double _tiny;

    /// <summary>Creates an integrator for the specified system.</summary>
    /// <param name="evaluate">The derivative callback, invoked synchronously for each requested sample.</param>
    /// <param name="maximumSteps">The maximum number of accepted steps for an interval.</param>
    /// <param name="tiny">The nonnegative floor added when estimating a component's scale.</param>
    /// <exception cref="ArgumentNullException">The evaluator is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The step limit is nonpositive or the scale floor is negative or nonfinite.</exception>
    public OdeIntegrator(OdeDerivative evaluate, int maximumSteps = 10_000, double tiny = 1e-24)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maximumSteps);
        if (tiny < 0.0 || !double.IsFinite(tiny))
            throw new ArgumentOutOfRangeException(nameof(tiny));

        _evaluate = evaluate;
        _maximumSteps = maximumSteps;
        _tiny = tiny;
    }

    /// <summary>Integrates the system from a zero state using adaptive Cash–Karp steps.</summary>
    /// <param name="destination">The destination, whose length specifies the number of state components.</param>
    /// <param name="start">The initial parameter.</param>
    /// <param name="end">The final parameter. It may be less than <paramref name="start"/>.</param>
    /// <param name="relativeTolerance">The finite positive tolerance applied to the scaled error.</param>
    /// <param name="initialStep">The initial step. Its sign is set from the interval direction.</param>
    /// <param name="minimumStep">The suggested step magnitude at or below which the solver stops before reaching the endpoint. A negative value disables this check.</param>
    /// <param name="steps">The counts of accepted steps, including those completed before a failure.</param>
    /// <param name="componentScale">Optional minimum error scales, one per component.</param>
    /// <returns>The integration outcome.</returns>
    /// <remarks>
    /// Input values in <paramref name="destination"/> are ignored during integration. It is written only
    /// when the endpoint is reached. An effectively zero interval or initial step returns success with
    /// zero counts and preserves the destination. Evaluator exceptions propagate.
    /// </remarks>
    public OdeIntegrationStatus IntegrateFromZero(
        Span<double> destination, double start, double end, double relativeTolerance, double initialStep,
        double minimumStep, out OdeStepCounts steps, ReadOnlySpan<double> componentScale = default) =>
        IntegrateFromZero(destination, start, end, new(relativeTolerance, initialStep, minimumStep, componentScale),
            out steps);

    /// <summary>Integrates derivatives that depend only on the parameter, using two independent step error estimates.</summary>
    /// <inheritdoc cref="IntegrateFromZero(Span{double}, double, double, double, double, double, out OdeStepCounts, ReadOnlySpan{double})"/>
    /// <remarks>The derivative callback must ignore its state argument. The fifth divided difference detects
    /// steps on which the embedded error estimate cancels despite a nonzero quadrature error.</remarks>
    public OdeIntegrationStatus IntegrateQuadratureFromZero(
        Span<double> destination, double start, double end, double relativeTolerance, double initialStep,
        double minimumStep, out OdeStepCounts steps, ReadOnlySpan<double> componentScale = default) =>
        IntegrateFromZero(destination, start, end,
            new(relativeTolerance, initialStep, minimumStep, componentScale, quadrature: true), out steps);

    /// <summary>Integrates the system from zero with the specified accuracy and error control.</summary>
    /// <param name="destination">The destination, whose length specifies the number of state components.</param>
    /// <param name="start">The initial parameter.</param>
    /// <param name="end">The final parameter, in either direction from <paramref name="start"/>.</param>
    /// <param name="options">Step sizes, error scales, and optional sample rounding bounds.</param>
    /// <param name="steps">The counts of accepted steps, including those completed before a failure.</param>
    /// <returns>The integration outcome.</returns>
    /// <remarks>The destination changes only after reaching the endpoint and passing the accumulated
    /// uncertainty check. Effectively zero intervals or initial steps preserve the destination.
    /// Evaluator exceptions propagate.</remarks>
    public OdeIntegrationStatus IntegrateFromZero(
        Span<double> destination, double start, double end, OdeIntegrationOptions options, out OdeStepCounts steps)
    {
        steps = default;
        var size = destination.Length;
        var interval = end - start;
        var componentScale = options.ComponentScale;
        var sampleRounding = options.SampleRounding;
        var rate = options.ErrorScaleRate;
        if (size == 0 || !double.IsFinite(interval) || !IsPositiveFinite(options.RelativeTolerance)
            || !double.IsFinite(options.InitialStep) || !double.IsFinite(options.MinimumStep)
            || (!componentScale.IsEmpty && (componentScale.Length != size || !AllFinite(componentScale)))
            || (!sampleRounding.IsEmpty && (sampleRounding.Length != size || !AreNonnegativeFinite(sampleRounding)))
            || (rate.HasValue && (!double.IsFinite(rate.Value) || rate.Value < 0)))
            return OdeIntegrationStatus.InvalidInput;

        if (AreSame(start, end) || AreSame(options.InitialStep, EffectiveZero))
            return OdeIntegrationStatus.Success;

        var state = new double[size];
        var derivative = new double[size];
        var scale = new double[size];
        var workspace = new CashKarpWorkspace(size);
        Span<double> owed = sampleRounding.IsEmpty ? default : new double[size];
        Span<double> totalOwed = sampleRounding.IsEmpty ? default : new double[size];
        var parameter = start;
        var attemptedStep = Math.CopySign(options.InitialStep, interval);
        var withoutRetry = 0;
        var afterRetry = 0;
        for (var stepIndex = 0; stepIndex < _maximumSteps; stepIndex++)
        {
            if (!Evaluate(parameter, state, derivative))
                return OdeIntegrationStatus.EvaluationFailed;

            for (var i = 0; i < size; i++)
            {
                var estimate = rate.HasValue ? _tiny :
                    Math.Abs(state[i]) + Math.Abs(derivative[i] * attemptedStep) + _tiny;
                if (!double.IsFinite(estimate))
                    return OdeIntegrationStatus.EvaluationFailed;
                if (!componentScale.IsEmpty)
                    estimate = Math.Max(estimate, componentScale[i]);
                scale[i] = estimate;
            }

            var remaining = end - parameter;
            var stepEnd = parameter + attemptedStep;
            if (Math.Abs(attemptedStep) >= Math.Abs(remaining) || stepEnd == end)
            {
                attemptedStep = remaining;
                stepEnd = end;
            }

            var status = StepCashKarp(workspace, ref parameter, state, derivative, scale, attemptedStep, stepEnd,
                options, owed, out var acceptedStep, out var nextStep);
            if (status != OdeIntegrationStatus.Success)
                return status;

            if (acceptedStep == attemptedStep)
                withoutRetry++;
            else
                afterRetry++;
            steps = new(withoutRetry, afterRetry);
            for (var i = 0; i < owed.Length; i++)
                totalOwed[i] += owed[i];

            if (parameter == end)
            {
                for (var i = 0; i < totalOwed.Length; i++)
                {
                    var estimate = Math.Abs(state[i]) + rate.GetValueOrDefault() * Math.Abs(interval);
                    if (!componentScale.IsEmpty)
                        estimate = Math.Max(estimate, componentScale[i]);
                    if (!double.IsFinite(totalOwed[i]) || totalOwed[i] > options.RelativeTolerance * estimate)
                        return OdeIntegrationStatus.AccuracyUnachievable;
                }
                state.AsSpan().CopyTo(destination);
                return OdeIntegrationStatus.Success;
            }
            if (Math.Abs(nextStep) <= options.MinimumStep)
                return OdeIntegrationStatus.StepTooSmall;

            attemptedStep = nextStep;
        }
        return OdeIntegrationStatus.StepLimitExceeded;
    }

    /// <summary>Advances the system by one classical fourth-order Runge–Kutta step.</summary>
    /// <param name="parameter">The starting parameter.</param>
    /// <param name="step">The signed change in the parameter.</param>
    /// <param name="state">The state at the starting parameter.</param>
    /// <param name="derivative">The precomputed derivative at the starting parameter.</param>
    /// <param name="destination">The destination for the advanced state, with space for every component.</param>
    /// <returns>The step outcome.</returns>
    /// <remarks>The destination may overlap the inputs. Evaluator exceptions propagate.</remarks>
    public OdeIntegrationStatus AdvanceRungeKutta4(double parameter, double step, ReadOnlySpan<double> state,
        ReadOnlySpan<double> derivative, Span<double> destination)
    {
        if (destination.Length < state.Length || !IsValidStep(parameter, step, state, derivative))
            return OdeIntegrationStatus.InvalidInput;

        const int stackLimit = 64;
        Span<double> sample = state.Length <= stackLimit ? stackalloc double[state.Length] : new double[state.Length];
        Span<double> laterDerivative = state.Length <= stackLimit ? stackalloc double[state.Length] : new double[state.Length];
        Span<double> sumMidpoint = state.Length <= stackLimit ? stackalloc double[state.Length] : new double[state.Length];
        // A callback that omits a component observes the same zeroed workspace on either allocation path.
        laterDerivative.Clear();
        sumMidpoint.Clear();
        var halfStep = 0.5 * step;
        var midpoint = parameter + halfStep;
        for (var i = 0; i < state.Length; i++)
            sample[i] = state[i] + halfStep * derivative[i];
        if (!Evaluate(midpoint, sample, laterDerivative))
            return OdeIntegrationStatus.EvaluationFailed;

        for (var i = 0; i < state.Length; i++)
            sample[i] = state[i] + halfStep * laterDerivative[i];
        if (!Evaluate(midpoint, sample, sumMidpoint))
            return OdeIntegrationStatus.EvaluationFailed;

        for (var i = 0; i < state.Length; i++)
        {
            sample[i] = state[i] + step * sumMidpoint[i];
            sumMidpoint[i] += laterDerivative[i];
        }
        if (!Evaluate(parameter + step, sample, laterDerivative))
            return OdeIntegrationStatus.EvaluationFailed;

        var sixthStep = step / 6.0;
        for (var i = 0; i < state.Length; i++)
            sample[i] = state[i] + sixthStep * (derivative[i] + laterDerivative[i] + 2.0 * sumMidpoint[i]);
        if (!AllFinite(sample))
            return OdeIntegrationStatus.EvaluationFailed;

        sample.CopyTo(destination);
        return OdeIntegrationStatus.Success;
    }

    private bool Evaluate(double parameter, ReadOnlySpan<double> state, Span<double> derivative) =>
        double.IsFinite(parameter) && AllFinite(state) && _evaluate(parameter, state, derivative) && AllFinite(derivative);

    /// <summary>Checks the parameter, step, and state supplied to an ODE stepping algorithm.</summary>
    internal static bool IsValidStep(double parameter, double step, ReadOnlySpan<double> state, ReadOnlySpan<double> derivative) =>
        !state.IsEmpty && derivative.Length == state.Length && double.IsFinite(parameter)
        && double.IsFinite(step) && AllFinite(state) && AllFinite(derivative);

    /// <summary>Checks that every component has a finite floating-point value.</summary>
    internal static bool AllFinite(ReadOnlySpan<double> values)
    {
        foreach (var value in values)
        {
            if (!double.IsFinite(value))
                return false;
        }
        return true;
    }

    /// <summary>Checks the domain of a positive tolerance or scale.</summary>
    internal static bool IsPositiveFinite(double value) => value > 0.0 && double.IsFinite(value);

    private static bool AreNonnegativeFinite(ReadOnlySpan<double> values)
    {
        foreach (var value in values)
        {
            if (value < 0 || !double.IsFinite(value))
                return false;
        }
        return true;
    }

    private static bool AreSame(double first, double second) =>
        Math.Abs(first - second) <= EffectiveZero * (1 + Math.Max(Math.Abs(first), Math.Abs(second)));
}
