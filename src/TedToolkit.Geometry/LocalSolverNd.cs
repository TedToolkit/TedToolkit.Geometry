// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmLocalSolveNd.h and SmLocalSolveNd.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents the evaluator's acceptance and secondary accuracy checks.</summary>
/// <param name="IsAccepted">Whether the evaluator considers the sample a solution.</param>
/// <param name="NeedsRefinement">Whether the separate geometry accuracy measure requires refinement of the initial sample.</param>
public readonly record struct LocalSystemEvaluation(bool IsAccepted = false, bool NeedsRefinement = false);

/// <summary>Evaluates a square system of scalar equations and optionally its Jacobian.</summary>
/// <param name="parameters">The evaluated parameter vector.</param>
/// <param name="equations">The destination for all equation values.</param>
/// <param name="jacobian">The destination matrix, with equations as rows and parameters as columns. Null requests values only.</param>
/// <param name="domain">The domain supplied by the caller, if present.</param>
/// <param name="evaluation">Optional acceptance and accuracy feedback. The default uses equation residuals.</param>
/// <returns>Whether the requested quantities were evaluated.</returns>
/// <remarks>The solver reuses the buffers. Populate every requested entry and keep the matrix shape unchanged.</remarks>
public delegate bool LocalSystemFunction(ReadOnlySpan<double> parameters, Span<double> equations,
    DenseMatrix? jacobian, ParameterDomain? domain, out LocalSystemEvaluation evaluation);

/// <summary>Specifies how nonperiodic boundary hits stop a multidimensional solve.</summary>
public enum LocalSystemBoundaryPolicy
{
    /// <summary>Allows at most two recorded iterations in which every coordinate hit a bound.</summary>
    AllCoordinates,

    /// <summary>Stops when the total number of qualifying coordinate hits exceeds the configured limit.</summary>
    TotalHits,

    /// <summary>Clamps coordinates and disregards boundary hits for termination.</summary>
    Ignore,
}

/// <summary>Configures the multidimensional Newton solver.</summary>
public sealed record LocalSystemOptions
{
    /// <summary>Gets the absolute sum-of-residuals threshold for full convergence.</summary>
    public double DesiredAccuracy { get; init; } = 1e-13;

    /// <summary>Gets the maximum number of Newton iterations after the initial sample.</summary>
    public int MaximumIterations { get; init; } = 100;

    /// <summary>Gets the termination policy for repeated clamping.</summary>
    public LocalSystemBoundaryPolicy BoundaryPolicy { get; init; } = LocalSystemBoundaryPolicy.AllCoordinates;

    /// <summary>Gets the allowed number of qualifying hits under the total-hit policy.</summary>
    public int MaximumTotalBoundaryHits { get; init; } = 3;

    /// <summary>Gets whether nonimproving steps can be shortened and retried in both directions.</summary>
    public bool StepCuttingEnabled { get; init; }
}

/// <summary>Represents the reason and diagnostics returned by a multidimensional solve.</summary>
/// <param name="Outcome">The termination outcome.</param>
/// <param name="Residual">The sum of absolute equation values at the returned parameters, or NaN when those values are unavailable.</param>
/// <param name="Iteration">The zero-based Newton iteration at exit, or the iteration limit when exhausted.</param>
/// <param name="TotalBoundaryHits">The number of counted coordinate hits with a sufficiently large raw step.</param>
/// <param name="AllBoundaryHits">The number of counted iterations with hits on every coordinate.</param>
public readonly record struct LocalSystemResult(LocalSolveOutcome Outcome, double Residual, int Iteration = 0,
    long TotalBoundaryHits = 0, int AllBoundaryHits = 0)
{
    /// <summary>Gets whether the parameters meet an acceptance criterion.</summary>
    public bool HasSolution => Outcome is LocalSolveOutcome.Converged or LocalSolveOutcome.Approximate;
}

/// <summary>Solves a square nonlinear system with the multidimensional SMLib Newton–Raphson algorithm.</summary>
public sealed partial class LocalSolverNd
{
    private const double EffectiveZero = 1e-12;
    private const double BestResidualLimit = 1e20;
    private readonly LocalSystemFunction _evaluate;
    private readonly ParameterDomain? _domain;
    private readonly LocalSystemOptions _options;

    /// <summary>Creates a solver with the supplied evaluator and optional parameter bounds.</summary>
    /// <param name="evaluate">The scalar-equation evaluator.</param>
    /// <param name="domain">The parameter intervals and periodicity, if supplied.</param>
    /// <param name="options">The optional solver settings. Null uses the SMLib defaults.</param>
    /// <exception cref="ArgumentNullException">The evaluator is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An option falls outside its valid range.</exception>
    public LocalSolverNd(LocalSystemFunction evaluate, ParameterDomain? domain = null, LocalSystemOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        options ??= new();
        if (!IsNonnegativeFinite(options.DesiredAccuracy) || options.MaximumIterations < 0
            || options.MaximumTotalBoundaryHits < 0 || options.BoundaryPolicy is < LocalSystemBoundaryPolicy.AllCoordinates or > LocalSystemBoundaryPolicy.Ignore)
            throw new ArgumentOutOfRangeException(nameof(options));

        _evaluate = evaluate;
        _domain = domain;
        _options = options;
    }

    /// <summary>Gets the optional domain used to constrain trial steps.</summary>
    public ParameterDomain? Domain => _domain;

    /// <summary>Finds a candidate near the supplied parameter vector.</summary>
    /// <param name="guess">The initial vector, with one through 1000 components. It is evaluated before bounds are applied.</param>
    /// <param name="acceptableAccuracy">The finite nonnegative threshold for accepting a final approximate solution.</param>
    /// <param name="destination">Space for the returned vector. It may overlap <paramref name="guess"/>.</param>
    /// <returns>The outcome and diagnostics. A nonconverged solve can still return a candidate.</returns>
    /// <remarks>
    /// Invalid input preserves the destination. If the initial evaluation or the final reevaluation
    /// of a saved candidate fails, the returned vector identifies that point and its residual is unavailable.
    /// Evaluator exceptions propagate.
    /// </remarks>
    public LocalSystemResult Solve(ReadOnlySpan<double> guess, double acceptableAccuracy, Span<double> destination)
    {
        var size = guess.Length;
        if (size == 0 || size > LuFactorization.MaximumOrder || destination.Length < size || !AllFinite(guess)
            || !IsNonnegativeFinite(acceptableAccuracy) || (_domain is not null && _domain.Dimension != size))
            return new(LocalSolveOutcome.InvalidInput, double.NaN);

        var current = new EvaluationPoint(size);
        guess.CopyTo(current.Parameters);
        if (!TryEvaluate(current))
            return Complete(current, LocalSolveOutcome.EvaluationFailed, double.NaN, 0, 0, 0, destination);
        var desired = _options.DesiredAccuracy;
        if (current.Evaluation.IsAccepted || (current.Residual < desired && !current.Evaluation.NeedsRefinement))
            return Complete(current, LocalSolveOutcome.Converged, current.Residual, 0, 0, 0, destination);

        var best = current.Parameters.ToArray();
        var bestResidual = current.Residual;
        var clamped = new EvaluationPoint(size);
        var scaled = new EvaluationPoint(size);
        var raw = new double[size];
        var step = new double[size];
        var pendingHits = new int[size];
        var countedHits = new BoundaryHits();
        var wasClamped = false;
        var outcome = LocalSolveOutcome.NoSolution;
        var iteration = 0;
        for (; iteration < _options.MaximumIterations; iteration++)
        {
            for (var i = 0; i < size; i++)
                step[i] = -current.Equations[i];
            var linearStatus = current.Jacobian.Solve(step, step);
            if (linearStatus is not (LinearSolveStatus.Success or LinearSolveStatus.RegularizedPivot) || !AllFinite(step))
            {
                outcome = LocalSolveOutcome.BadJacobian;
                break;
            }

            var scale = 1.0;
            EvaluationPoint? trial;
            while (true)
            {
                var stepSize = BuildTrial(current.Parameters, step, scale, raw);
                if (stepSize < desired * desired)
                {
                    outcome = current.Residual < acceptableAccuracy ? LocalSolveOutcome.Approximate
                        : wasClamped ? LocalSolveOutcome.OutOfBounds : LocalSolveOutcome.NoSolution;
                    return Complete(current, outcome, current.Residual, iteration, countedHits.Total, countedHits.All, destination);
                }

                trial = EvaluateTrial(current, clamped, scaled, step, scale, raw, pendingHits, out wasClamped);
                if (trial is null)
                    break;
                if (trial.Evaluation.IsAccepted || trial.Residual < desired)
                    return Complete(trial, LocalSolveOutcome.Converged, trial.Residual, iteration,
                        countedHits.Total, countedHits.All, destination);

                if (!_options.StepCuttingEnabled || trial.Residual < current.Residual || current.Residual <= acceptableAccuracy
                    || Math.Abs(scale) <= 0.0001)
                    break;

                scale /= 10.0;
                if (scale is > 0.0 and < 0.001)
                    scale = -1.0;
            }

            if (trial is null)
            {
                outcome = LocalSolveOutcome.EvaluationFailed;
                break;
            }

            if (iteration > 2 && trial.Residual >= current.Residual && current.Residual < acceptableAccuracy / 100.0)
            {
                outcome = LocalSolveOutcome.Approximate;
                break;
            }
            if (iteration > 2 && Math.Abs(trial.Residual - current.Residual) < current.Residual * 1e-6
                && current.Residual > acceptableAccuracy / 100.0)
                break;

            if (trial.Residual < bestResidual)
            {
                bestResidual = trial.Residual;
                trial.Parameters.CopyTo(best, 0);
            }

            var actualStep = SumDistance(current.Parameters, trial.Parameters);
            if (ReferenceEquals(trial, clamped))
                (current, clamped) = (clamped, current);
            else
                (current, scaled) = (scaled, current);
            if (actualStep < EffectiveZero * EffectiveZero)
                break;

            if (UpdateBoundaryHits(step, pendingHits, ref countedHits))
            {
                outcome = LocalSolveOutcome.OutOfBounds;
                break;
            }
        }

        var residual = current.Residual;
        if (residual > bestResidual && bestResidual < BestResidualLimit)
        {
            residual = bestResidual;
            best.AsSpan().CopyTo(current.Parameters);
            // The saved point must still evaluate before its previous residual can certify a solution.
            if (!TryEvaluate(current))
                return Complete(current, LocalSolveOutcome.EvaluationFailed, double.NaN, iteration,
                    countedHits.Total, countedHits.All, destination);
        }

        if (residual < desired)
            outcome = LocalSolveOutcome.Converged;
        else if (residual < acceptableAccuracy)
            outcome = LocalSolveOutcome.Approximate;
        return Complete(current, outcome, residual, iteration, countedHits.Total, countedHits.All, destination);
    }

    private bool TryEvaluate(EvaluationPoint point)
    {
        if (!AllFinite(point.Parameters)
            || !_evaluate(point.Parameters, point.Equations, point.Jacobian, _domain, out var evaluation)
            || point.Jacobian.RowCount != point.Parameters.Length || point.Jacobian.ColumnCount != point.Parameters.Length)
            return false;

        var residual = 0.0;
        foreach (var value in point.Equations)
            residual += Math.Abs(value);
        if (!double.IsFinite(residual))
            return false;

        for (var row = 0; row < point.Jacobian.RowCount; row++)
        {
            if (!AllFinite(point.Jacobian.GetRowSpan(row)))
                return false;
        }
        point.Residual = residual;
        point.Evaluation = evaluation;
        return true;
    }

    private static LocalSystemResult Complete(EvaluationPoint candidate, LocalSolveOutcome outcome, double residual,
        int iteration, long totalHits, int allHits, Span<double> destination)
    {
        candidate.Parameters.AsSpan().CopyTo(destination);
        return new(outcome, residual, iteration, totalHits, allHits);
    }

    private static double SumDistance(ReadOnlySpan<double> first, ReadOnlySpan<double> second)
    {
        var sum = 0.0;
        for (var i = 0; i < first.Length; i++)
            sum += Math.Abs(first[i] - second[i]);
        return sum;
    }

    private static bool IsNonnegativeFinite(double value) => value >= 0.0 && double.IsFinite(value);

    /// <summary>Checks that every value belongs to a finite vector.</summary>
    internal static bool AllFinite(ReadOnlySpan<double> values)
    {
        foreach (var value in values)
        {
            if (!double.IsFinite(value))
                return false;
        }
        return true;
    }

    private sealed class EvaluationPoint(int size)
    {
        public double[] Parameters { get; } = new double[size];
        public double[] Equations { get; } = new double[size];
        public DenseMatrix Jacobian { get; } = new(size, size);
        public LocalSystemEvaluation Evaluation { get; set; }
        public double Residual { get; set; }
    }

    private struct BoundaryHits
    {
        public long Total;
        public int All;
    }
}
