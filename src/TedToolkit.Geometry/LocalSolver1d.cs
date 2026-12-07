// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmLocalSolve1d.h and SmLocalSolve1d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents the value, derivative, and optional root acceptance of a scalar evaluation.</summary>
/// <param name="Value">The function value at the requested parameter.</param>
/// <param name="Derivative">The first derivative, required by Newton and Brent searches.</param>
/// <param name="IsAccepted">Whether the evaluator considers the parameter an acceptable root.</param>
public readonly record struct LocalFunctionSample(double Value, double Derivative, bool IsAccepted = false);

/// <summary>Evaluates the scalar function used by a local search.</summary>
/// <param name="parameter">The requested parameter.</param>
/// <param name="signalErrors">Whether a declined evaluation is unexpected. The initial Newton probe can decline without signaling.</param>
/// <param name="sample">The computed sample.</param>
/// <returns>Whether evaluation succeeded.</returns>
public delegate bool LocalFunction1d(double parameter, bool signalErrors, out LocalFunctionSample sample);

/// <summary>Represents the termination of a scalar local search.</summary>
public enum LocalSolveOutcome
{
    /// <summary>The search exhausted its recovery paths without accepting a solution.</summary>
    NoSolution,

    /// <summary>The evaluator or the active search reached its convergence criterion.</summary>
    Converged,

    /// <summary>A bracket endpoint or a nearby candidate was accepted without full convergence.</summary>
    Approximate,

    /// <summary>The iteration repeatedly attempted to leave the permitted interval.</summary>
    OutOfBounds,

    /// <summary>The supplied parameters or tolerances are invalid.</summary>
    InvalidInput,

    /// <summary>A required evaluation failed or produced a nonfinite value.</summary>
    EvaluationFailed,

    /// <summary>The Brent iteration limit was reached before convergence.</summary>
    IterationLimit,

    /// <summary>The system's Jacobian could not furnish a finite Newton step.</summary>
    BadJacobian,
}

/// <summary>Represents the outcome and latest reported candidate of a scalar search.</summary>
/// <param name="Outcome">The search outcome.</param>
/// <param name="Parameter">The candidate parameter, or NaN when there is no candidate.</param>
/// <param name="Value">The candidate value in the evaluator's original sign, the average for a collapsed bracket tie, or NaN when unavailable.</param>
/// <param name="Iteration">The bracket refinement count or the zero-based Newton iteration position.</param>
/// <param name="LowerBoundaryHits">The number of consecutive lower boundary hits at termination.</param>
/// <param name="UpperBoundaryHits">The number of consecutive upper boundary hits at termination.</param>
public readonly record struct LocalSolveResult(LocalSolveOutcome Outcome, double Parameter, double Value,
    int Iteration = 0, int LowerBoundaryHits = 0, int UpperBoundaryHits = 0)
{
    /// <summary>Gets whether the search accepted a converged or approximate candidate.</summary>
    public bool HasSolution => Outcome is LocalSolveOutcome.Converged or LocalSolveOutcome.Approximate;
}

/// <summary>Provides scalar local searches using an application-supplied value and derivative evaluator.</summary>
public sealed partial class LocalSolver1d
{
    private const double EffectiveZero = 1e-12;
    private readonly LocalFunction1d _evaluate;
    private readonly int _maximumIterations;

    /// <summary>Creates a local solver for a scalar function.</summary>
    /// <param name="evaluate">The evaluator, called synchronously for each requested sample.</param>
    /// <param name="maximumIterations">The nominal iteration limit used by Newton and Brent.</param>
    /// <exception cref="ArgumentNullException">The evaluator is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The iteration limit is negative.</exception>
    public LocalSolver1d(LocalFunction1d evaluate, int maximumIterations = 100)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        ArgumentOutOfRangeException.ThrowIfNegative(maximumIterations);
        _evaluate = evaluate;
        _maximumIterations = maximumIterations;
    }

    /// <summary>Refines a signed root bracket with the SMLib bisection path.</summary>
    /// <param name="negativeParameter">The parameter with a nonpositive function value.</param>
    /// <param name="negativeValue">The previously evaluated nonpositive value.</param>
    /// <param name="positiveParameter">The parameter with a nonnegative function value.</param>
    /// <param name="positiveValue">The previously evaluated nonnegative value.</param>
    /// <param name="maximumSubdivisions">The maximum number of bracket refinements, including zero.</param>
    /// <returns>The accepted root, the closest bracket candidate, or an error.</returns>
    /// <remarks>
    /// The parameters may appear in either numerical order. The secant fraction is limited
    /// to [0.15, 0.85]. The evaluator's acceptance flag or an exact zero ends the search.
    /// Evaluator exceptions propagate.
    /// </remarks>
    public LocalSolveResult SolveByBisection(double negativeParameter, double negativeValue, double positiveParameter,
        double positiveValue, int maximumSubdivisions)
    {
        if (maximumSubdivisions < 0 || !double.IsFinite(positiveParameter - negativeParameter)
            || !double.IsFinite(negativeValue) || !double.IsFinite(positiveValue)
            || negativeValue > 0.0 || positiveValue < 0.0)
            return Failure(LocalSolveOutcome.InvalidInput);

        var negative = new SearchSample(negativeParameter, negativeValue, double.NaN);
        var positive = new SearchSample(positiveParameter, positiveValue, double.NaN);
        return RefineBracket(negative, positive, maximumSubdivisions);
    }

    private LocalSolveResult RefineBracket(SearchSample negative, SearchSample positive, int maximumSubdivisions)
    {
        if (negative.Value == 0.0 && positive.Value == 0.0)
            return AtBracketCandidate(negative, 0);

        for (var i = 0; i < maximumSubdivisions; i++)
        {
            var fraction = Math.Clamp(-negative.Value / (positive.Value - negative.Value), 0.15, 0.85);
            var parameter = negative.Parameter + fraction * (positive.Parameter - negative.Parameter);
            var scale = 1e-24 * Math.Abs(parameter);
            if (Math.Abs(parameter - positive.Parameter) < scale || Math.Abs(parameter - negative.Parameter) < scale)
            {
                var lowerMagnitude = Math.Abs(negative.Value);
                var upperMagnitude = Math.Abs(positive.Value);
                if (lowerMagnitude < upperMagnitude)
                    return AtBracketCandidate(negative, i);
                if (upperMagnitude < lowerMagnitude)
                    return AtBracketCandidate(positive, i);
                return new(LocalSolveOutcome.Approximate, (negative.Parameter + positive.Parameter) / 2.0,
                    (negative.Value + positive.Value) / 2.0, i);
            }

            if (!TryEvaluate(parameter, signalErrors: true, requireDerivative: false, out var sample))
                return Failure(LocalSolveOutcome.EvaluationFailed, i + 1);
            if (sample.IsAccepted || sample.Value == 0.0)
                return new(LocalSolveOutcome.Converged, sample.Parameter, sample.Value, i + 1);

            if (sample.Value > 0.0)
                positive = sample;
            else
                negative = sample;
        }

        return AtBracketCandidate(negative.Value + positive.Value >= 0.0 ? negative : positive, maximumSubdivisions);
    }

    private bool TryEvaluate(double parameter, bool signalErrors, bool requireDerivative, out SearchSample result)
    {
        result = default;
        if (!double.IsFinite(parameter) || !_evaluate(parameter, signalErrors, out var sample)
            || !double.IsFinite(sample.Value) || (requireDerivative && !double.IsFinite(sample.Derivative)))
            return false;

        result = new(parameter, sample.Value, sample.Derivative, sample.IsAccepted);
        return true;
    }

    private static LocalSolveResult AtBracketCandidate(SearchSample sample, int iteration) =>
        new(sample.Value == 0.0 ? LocalSolveOutcome.Converged : LocalSolveOutcome.Approximate,
            sample.Parameter, sample.Value, iteration);

    private static LocalSolveResult Failure(LocalSolveOutcome outcome, int iteration = 0) =>
        new(outcome, double.NaN, double.NaN, iteration);

    private readonly record struct SearchSample(double Parameter, double Value, double Derivative, bool IsAccepted = false);
}
