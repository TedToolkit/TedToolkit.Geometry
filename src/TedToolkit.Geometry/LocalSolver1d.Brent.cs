// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmLocalSolve1d::SolveByBrent, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class LocalSolver1d
{
    /// <summary>Finds a local extremum with the derivative-based Brent search.</summary>
    /// <param name="firstBound">Either outer parameter of the bracket.</param>
    /// <param name="guess">A strictly interior parameter with a better objective value than either bound.</param>
    /// <param name="secondBound">The other outer parameter of the bracket.</param>
    /// <param name="relativeTolerance">The finite, nonnegative relative step tolerance.</param>
    /// <param name="maximize">Whether to search for a maximum. The default searches for a minimum.</param>
    /// <returns>The accepted extremum, with the function value in its original sign, or an error.</returns>
    /// <remarks>
    /// The derivatives at the bounds should have opposite signs. The method begins by evaluating
    /// the guess and ignores root acceptance flags. Evaluator exceptions propagate.
    /// </remarks>
    public LocalSolveResult SolveByBrent(double firstBound, double guess, double secondBound, double relativeTolerance,
        bool maximize = false)
    {
        var lower = Math.Min(firstBound, secondBound);
        var upper = Math.Max(firstBound, secondBound);
        if (!double.IsFinite(upper - lower) || !(lower < guess && guess < upper)
            || !double.IsFinite(relativeTolerance) || relativeTolerance < 0.0)
            return Failure(LocalSolveOutcome.InvalidInput);

        return FindExtremum(lower, guess, upper, relativeTolerance, maximize);
    }

    private LocalSolveResult FindExtremum(double lower, double guess, double upper, double tolerance, bool maximize)
    {
        if (!TryEvaluate(guess, signalErrors: true, requireDerivative: true, out var current))
            return Failure(LocalSolveOutcome.EvaluationFailed);

        var sign = maximize ? -1.0 : 1.0;
        current = ForComparison(current, sign);
        var previous = new SearchSample(guess, 0.0, 0.0);
        var older = previous;
        var step = 0.0;
        var lastDistance = 0.0;

        for (var i = 0; i < _maximumIterations; i++)
        {
            var x = current.Parameter;
            var minimumStep = tolerance * Math.Abs(x) + EffectiveZero;
            var useBisection = true;
            if (Math.Abs(lastDistance) > minimumStep)
            {
                var firstStep = SecantStep(current, previous, upper - lower);
                var secondStep = SecantStep(current, older, upper - lower);
                var firstUsable = IsBrentStepUsable(x, current.Derivative, firstStep, lower, upper);
                var secondUsable = IsBrentStepUsable(x, current.Derivative, secondStep, lower, upper);

                var oldDistance = lastDistance;
                lastDistance = step;
                if (firstUsable || secondUsable)
                {
                    step = firstUsable && (!secondUsable || Math.Abs(firstStep) < Math.Abs(secondStep))
                        ? firstStep : secondStep;
                    if (Math.Abs(step) <= Math.Abs(0.5 * oldDistance))
                    {
                        useBisection = false;
                        var trial = x + step;
                        if (trial - lower < 2.0 * minimumStep || upper - trial < 2.0 * minimumStep)
                            step = WithSign(minimumStep, step);
                    }
                }
            }
            if (useBisection)
            {
                lastDistance = current.Derivative >= 0.0 ? lower - x : upper - x;
                step = 0.5 * lastDistance;
            }

            var smallStep = Math.Abs(step) < minimumStep;
            var parameter = x + (smallStep ? WithSign(minimumStep, step) : step);
            if (smallStep)
            {
                if (parameter <= lower)
                    parameter = (x + lower) / 2.0;
                if (parameter >= upper)
                    parameter = (x + upper) / 2.0;
            }
            else if (parameter == x)
                return AtExtremum(current, sign, i + 1);

            if (!TryEvaluate(parameter, signalErrors: true, requireDerivative: true, out var candidate))
                return Failure(LocalSolveOutcome.EvaluationFailed, i + 1);
            candidate = ForComparison(candidate, sign);

            if (smallStep && (parameter == x || candidate.Value >= current.Value))
                return AtExtremum(current, sign, i + 1);

            if (candidate.Value <= current.Value)
            {
                if (parameter >= x)
                    lower = x;
                else
                    upper = x;

                older = previous;
                previous = current;
                current = candidate;
            }
            else
            {
                if (parameter < x)
                    lower = parameter;
                else
                    upper = parameter;

                if (candidate.Value <= previous.Value || previous.Parameter == x)
                {
                    older = previous;
                    previous = candidate;
                }
                else if (candidate.Value < older.Value || older.Parameter == x || older.Parameter == previous.Parameter)
                    older = candidate;
            }
        }

        return Failure(LocalSolveOutcome.IterationLimit, _maximumIterations);
    }

    private static SearchSample ForComparison(SearchSample sample, double sign) =>
        sample with { Value = sign * sample.Value, Derivative = sign * sample.Derivative };

    private static double SecantStep(SearchSample sample, SearchSample comparison, double width) =>
        comparison.Derivative != sample.Derivative && comparison.Parameter != sample.Parameter
            ? (comparison.Parameter - sample.Parameter) * sample.Derivative / (sample.Derivative - comparison.Derivative)
            : 2.0 * width;

    private static bool IsBrentStepUsable(double parameter, double derivative, double step, double lower, double upper)
    {
        var trial = parameter + step;
        return (lower - trial) * (trial - upper) > 0.0 && derivative * step <= 0.0;
    }

    private static double WithSign(double magnitude, double sign) => sign >= 0.0 ? magnitude : -magnitude;

    private static LocalSolveResult AtExtremum(SearchSample sample, double sign, int iteration) =>
        new(LocalSolveOutcome.Converged, sample.Parameter, sign * sample.Value, iteration);
}
