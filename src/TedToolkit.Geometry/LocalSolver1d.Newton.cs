// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmLocalSolve1d::SolveIt, SolveOscillating, and SmIterQueue1d, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Specifies the requested result of a scalar local search.</summary>
public enum LocalSearchObjective
{
    /// <summary>Searches for a zero of the evaluator's function.</summary>
    Root,

    /// <summary>Allows Brent recovery when the Newton samples bracket a minimum.</summary>
    Minimum,

    /// <summary>Allows Brent recovery when the Newton samples bracket a maximum.</summary>
    Maximum,
}

public sealed partial class LocalSolver1d
{
    /// <summary>Runs the native Newton iteration and its bracket and oscillation recovery paths.</summary>
    /// <param name="guess">The initial parameter. A bounded solve clamps it to the supplied interval.</param>
    /// <param name="acceptableAccuracy">The finite, nonnegative absolute residual accepted from a recovery path.</param>
    /// <param name="interval">The finite step-scaling interval. Null allows Newton steps at their full size.</param>
    /// <param name="desiredAccuracy">The finite, nonnegative absolute residual for full convergence.</param>
    /// <param name="objective">Whether recovery may use Brent to find a minimum or maximum.</param>
    /// <param name="periodic">Whether a step past a constrained endpoint wraps across the seam.</param>
    /// <param name="constrainToInterval">Whether the supplied interval limits parameters as well as step sizes.</param>
    /// <returns>The accepted solution, latest candidate, or error, with boundary diagnostics.</returns>
    /// <remarks>
    /// The initial evaluator call requests quiet failure. A constrained solve retries an unsuccessful
    /// initial evaluation at a nearby parameter. The evaluator's acceptance flag can end Newton
    /// iteration before the residual reaches the requested accuracy. Evaluator exceptions propagate.
    /// </remarks>
    public LocalSolveResult Solve(double guess, double acceptableAccuracy, ParameterInterval? interval = null,
        double desiredAccuracy = EffectiveZero, LocalSearchObjective objective = LocalSearchObjective.Root,
        bool periodic = false, bool constrainToInterval = true)
    {
        var domain = interval.GetValueOrDefault();
        var constrained = interval.HasValue && constrainToInterval;
        if (!double.IsFinite(guess) || !IsNonnegativeFinite(acceptableAccuracy) || !IsNonnegativeFinite(desiredAccuracy)
            || (interval.HasValue && !IsNonnegativeFinite(domain.Length)) || (periodic && (!constrained || domain.Length <= 0.0))
            || objective is < LocalSearchObjective.Root or > LocalSearchObjective.Maximum)
            return Failure(LocalSolveOutcome.InvalidInput);

        if (constrained)
            guess = domain.Clamp(guess);
        if (!TryEvaluate(guess, signalErrors: false, requireDerivative: true, out var initial))
        {
            if (!constrained)
                return Failure(LocalSolveOutcome.EvaluationFailed);

            var offset = domain.Length / 1000.0;
            var nearby = guess + offset;
            if (!domain.Contains(nearby))
                nearby = guess - offset;
            if (!TryEvaluate(nearby, signalErrors: true, requireDerivative: true, out initial))
                return Failure(LocalSolveOutcome.EvaluationFailed);
        }

        if (initial.IsAccepted)
            return new(LocalSolveOutcome.Converged, initial.Parameter, initial.Value);

        Span<double> steps = stackalloc double[8];
        var state = new NewtonState(steps, initial);
        var minimum = Math.Abs(initial.Value);
        var withoutImprovement = 0;
        var cutFactor = 1.0;
        var stepLimit = interval.HasValue ? 0.08 * domain.Length + EffectiveZero : double.PositiveInfinity;
        var termination = LocalSolveOutcome.NoSolution;

        for (; state.Iteration < _maximumIterations; state.Iteration++)
        {
            var current = state.Current;
            state.CollectBracket(current);
            if (Math.Abs(current.Value) < desiredAccuracy)
                return state.Result(LocalSolveOutcome.Converged);
            if (state.IsOscillating())
                return RecoverOscillation(ref state, guess, desiredAccuracy, acceptableAccuracy, objective);

            var derivative = Math.Abs(current.Derivative) <= EffectiveZero
                ? WithSign(1.0, current.Derivative) : current.Derivative;
            var step = -current.Value / derivative;
            if (Math.Abs(step) > stepLimit)
                step = WithSign(0.99 * stepLimit, step);
            if (state.Iteration > 20 && state.Iteration >= _maximumIterations - 1)
            {
                cutFactor *= 0.5;
                if (cutFactor > 0.0001)
                    state.Iteration -= 20;
            }
            step *= cutFactor;
            var parameter = current.Parameter + step;
            if (constrained && !domain.Contains(parameter))
            {
                if (periodic)
                    parameter = domain.Wrap(parameter);
                else if (!state.TryClamp(domain, ref parameter))
                {
                    termination = LocalSolveOutcome.OutOfBounds;
                    break;
                }
            }
            else
                state.LowerHits = state.UpperHits = 0;

            state.RememberCurrent();
            if (!TryEvaluate(parameter, signalErrors: true, requireDerivative: true, out var sample))
                return state.Result(LocalSolveOutcome.EvaluationFailed, double.NaN, double.NaN);
            state.Current = sample;

            var magnitude = Math.Abs(sample.Value);
            if (sample.IsAccepted || magnitude < desiredAccuracy)
                return state.Result(LocalSolveOutcome.Converged);

            if (magnitude < minimum)
            {
                withoutImprovement = 0;
                minimum = magnitude;
            }
            else if (++withoutImprovement >= 4 && magnitude < acceptableAccuracy)
                break;

            if (objective != LocalSearchObjective.Root && state.Iteration > 1 && state.TryGetExtremumBracket(objective, out var outer))
            {
                var extremum = FindExtremum(outer.Min, sample.Parameter, outer.Max, desiredAccuracy,
                    objective == LocalSearchObjective.Maximum);
                return state.Result(extremum.Outcome, extremum.Parameter, extremum.Value);
            }

            if (magnitude >= Math.Abs(current.Value) && sample.Value * current.Value > 0.0)
            {
                if (sample.Value != current.Value && sample.Parameter != current.Parameter && state.HasBracket)
                    break;
                if (Math.Abs(step) < EffectiveZero)
                    return state.Result(ClassifyRoot(magnitude, desiredAccuracy, acceptableAccuracy, termination));
            }
        }

        if (state.HasBracket)
        {
            var refined = RefineBracket(state.Negative, state.Positive, 20);
            if (refined.HasSolution)
                state.ReplaceCandidate(refined.Parameter, refined.Value);
        }

        var residual = Math.Abs(state.Current.Value);
        // The native fallback applies acceptable accuracy before assigning the convergence grade.
        return state.Result(residual < acceptableAccuracy
            ? ClassifyRoot(residual, desiredAccuracy, acceptableAccuracy, termination)
            : termination);
    }

    private LocalSolveResult RecoverOscillation(ref NewtonState state, double guess, double desiredAccuracy,
        double acceptableAccuracy, LocalSearchObjective objective)
    {
        var midpoint = 0.5 * (state.Previous.Parameter + state.Current.Parameter);
        if (!TryEvaluate(midpoint, signalErrors: true, requireDerivative: false, out var middle))
            return state.Result(LocalSolveOutcome.EvaluationFailed, double.NaN, double.NaN);
        var best = middle;

        if (!state.HasBracket)
            best = LookForInnerBracket(ref state, guess, middle);

        if (state.HasBracket)
        {
            var refined = RefineBracket(state.Negative, state.Positive, 40);
            if (refined.HasSolution)
            {
                // A bracketed discontinuity can be useful to a geometry caller, even with a large residual.
                var outcome = Math.Abs(refined.Value) < desiredAccuracy ? LocalSolveOutcome.Converged : LocalSolveOutcome.Approximate;
                return state.Result(outcome, refined.Parameter, refined.Value);
            }
        }

        double parameter;
        if (objective == LocalSearchObjective.Root)
            parameter = Math.Abs(best.Value) < Math.Abs(state.Current.Value) ? best.Parameter : midpoint;
        else
        {
            var previous = state.Previous.Parameter;
            var current = state.Current.Parameter;
            var extremum = FindExtremum(Math.Min(previous, current), best.Parameter, Math.Max(previous, current),
                desiredAccuracy, objective == LocalSearchObjective.Maximum);
            if (!extremum.HasSolution)
                return state.Result(extremum.Outcome, extremum.Parameter, extremum.Value);
            parameter = extremum.Parameter;
        }

        if (!TryEvaluate(parameter, signalErrors: true, requireDerivative: true, out var sample))
            return state.Result(LocalSolveOutcome.EvaluationFailed, double.NaN, double.NaN);

        var magnitude = Math.Abs(sample.Value);
        var outcomeAtInterior = objective != LocalSearchObjective.Root || sample.IsAccepted || magnitude < desiredAccuracy
            ? LocalSolveOutcome.Converged
            : magnitude <= acceptableAccuracy ? LocalSolveOutcome.Approximate : LocalSolveOutcome.NoSolution;
        return state.Result(outcomeAtInterior, sample.Parameter, sample.Value);
    }

    private SearchSample LookForInnerBracket(ref NewtonState state, double guess, SearchSample midpoint)
    {
        ReadOnlySpan<double> fractions = [0.25, 0.75, 0.13, 0.38, 0.82, 0.87, 0.01, 0.99];
        var best = midpoint;
        var sample = midpoint;
        var current = state.Current;
        var previous = state.Previous;
        foreach (var fraction in fractions)
        {
            var parameter = previous.Parameter + fraction * (current.Parameter - previous.Parameter);
            if (!TryEvaluate(parameter, signalErrors: true, requireDerivative: false, out var trial))
                continue;
            sample = trial;
            if (Math.Abs(sample.Value) < Math.Abs(best.Value))
                best = sample;
            if (sample.Value * current.Value <= 0.0)
                break;
        }

        if (sample.Value * current.Value <= 0.0)
        {
            var chooseCurrent = guess < sample.Parameter ? current.Parameter < previous.Parameter : current.Parameter > previous.Parameter;
            var outer = chooseCurrent ? current : previous;
            var negative = sample.Value > 0.0 ? outer : sample;
            var positive = sample.Value > 0.0 ? sample : outer;
            if (state.HasNegative && Math.Abs(state.Negative.Parameter - positive.Parameter) < Math.Abs(negative.Parameter - positive.Parameter))
                negative = state.Negative;
            if (state.HasPositive && Math.Abs(state.Positive.Parameter - negative.Parameter) < Math.Abs(positive.Parameter - negative.Parameter))
                positive = state.Positive;
            state.SetBracket(negative, positive);
        }

        return best;
    }

    private static LocalSolveOutcome ClassifyRoot(double magnitude, double desiredAccuracy, double acceptableAccuracy,
        LocalSolveOutcome failure) => magnitude < desiredAccuracy ? LocalSolveOutcome.Converged
        : magnitude < acceptableAccuracy ? LocalSolveOutcome.Approximate : failure;

    private static bool IsNonnegativeFinite(double value) => value >= 0.0 && double.IsFinite(value);

    private ref struct NewtonState(Span<double> steps, SearchSample initial)
    {
        private readonly Span<double> _steps = steps;
        private int _count;
        private int _next;
        private SearchSample _older;
        public SearchSample Previous { get; private set; }
        public SearchSample Current = initial;
        public int Iteration;
        public int LowerHits;
        public int UpperHits;
        public SearchSample Negative { get; private set; }
        public SearchSample Positive { get; private set; }
        public bool HasNegative { get; private set; }
        public bool HasPositive { get; private set; }
        public bool HasBracket => HasNegative && HasPositive;

        public void CollectBracket(SearchSample sample)
        {
            if (sample.Value < 0.0 && (!HasNegative || sample.Value > Negative.Value))
            {
                Negative = sample;
                HasNegative = true;
            }
            if (sample.Value > 0.0 && (!HasPositive || sample.Value < Positive.Value))
            {
                Positive = sample;
                HasPositive = true;
            }
        }

        public void SetBracket(SearchSample negative, SearchSample positive)
        {
            Negative = negative;
            Positive = positive;
            HasNegative = HasPositive = true;
        }

        public bool TryClamp(ParameterInterval interval, ref double parameter)
        {
            if (parameter < interval.Min)
            {
                parameter = interval.Min;
                LowerHits++;
                UpperHits = 0;
            }
            else if (parameter > interval.Max)
            {
                parameter = interval.Max;
                UpperHits++;
                LowerHits = 0;
            }
            return LowerHits <= 2 && UpperHits <= 2;
        }

        public void RememberCurrent()
        {
            _steps[_next] = Iteration == 0 ? 0.0 : Current.Parameter - Previous.Parameter;
            _next = (_next + 1) % _steps.Length;
            _count = Math.Min(_count + 1, _steps.Length);
            _older = Iteration > 1 ? Previous : Current;
            Previous = Current;
        }

        public bool IsOscillating()
        {
            if (_count < 6)
                return false;

            var even = 0.0;
            var odd = 0.0;
            for (var i = 0; i < _count; i += 2)
            {
                even += _steps[i];
                if (i + 1 < _count)
                    odd += _steps[i + 1];
            }
            return Math.Abs(even + odd) < (Math.Abs(even) + Math.Abs(odd)) / 100.0;
        }

        public bool TryGetExtremumBracket(LocalSearchObjective objective, out ParameterInterval bracket)
        {
            bracket = new(Previous.Parameter, _older.Parameter);
            var sign = objective == LocalSearchObjective.Maximum ? 1.0 : -1.0;
            return sign * Current.Value > sign * Previous.Value && sign * Current.Value > sign * _older.Value
                && bracket.Contains(Current.Parameter);
        }

        public void ReplaceCandidate(double parameter, double value) => Current = new(parameter, value, Current.Derivative);

        public LocalSolveResult Result(LocalSolveOutcome outcome) => Result(outcome, Current.Parameter, Current.Value);

        public LocalSolveResult Result(LocalSolveOutcome outcome, double parameter, double value) =>
            new(outcome, parameter, value, Iteration, LowerHits, UpperHits);
    }
}
