// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays regressions in geom/local_solve_nd.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class MultivariateSolverParityTests
{
    /// <summary>Compares nonlinear solves and their unsuccessful paths with the native kernel.</summary>
    [Test]
    [Arguments("cubic-analytic", LocalSolveOutcome.Converged)]
    [Arguments("cubic-difference", LocalSolveOutcome.Converged)]
    [Arguments("singular-jacobian", LocalSolveOutcome.BadJacobian)]
    [Arguments("initial-refused", LocalSolveOutcome.EvaluationFailed)]
    [Arguments("scaled-jacobian", LocalSolveOutcome.NoSolution)]
    [Arguments("scaled-refused", LocalSolveOutcome.NoSolution)]
    [Arguments("clamped-refused", LocalSolveOutcome.EvaluationFailed)]
    [Arguments("replay-refused", LocalSolveOutcome.EvaluationFailed)]
    public async Task Should_match_the_native_multivariate_solver(string scenario, LocalSolveOutcome outcome)
    {
        var native = await Read(scenario);
        double[] start = scenario switch
        {
            "initial-refused" => [1, 2],
            "scaled-jacobian" => [.5, 0],
            "replay-refused" => [0],
            _ => [0, 0],
        };
        ParameterDomain? domain = scenario switch
        {
            "scaled-jacobian" => new([new(0, 1.5), new(0, 1)]),
            "scaled-refused" or "clamped-refused" => new([new(0, 1), new(0, 1)]),
            _ => null,
        };
        var options = new LocalSystemOptions
        {
            MaximumIterations = scenario is "scaled-jacobian" or "replay-refused" ? 2 : 100,
        };
        var accuracy = scenario switch
        {
            "replay-refused" => 1.5,
            "cubic-analytic" or "cubic-difference" or "singular-jacobian" => 1e-6,
            _ => 1e-12,
        };
        var system = new EquationSet(scenario);
        var solver = new LocalSolverNd(system.Evaluate, domain, options);
        var candidate = new double[start.Length];
        var result = solver.Solve(start, accuracy, candidate);

        await Assert.That(result.Outcome).IsEqualTo(outcome);
        await Assert.That(result.HasSolution).IsEqualTo(native[0] == 1);
        await Assert.That((int)native[1]).IsEqualTo(outcome switch
        {
            LocalSolveOutcome.Converged => 1,
            LocalSolveOutcome.BadJacobian => 4,
            _ => 5,
        });
        await Assert.That(result.Iteration).IsEqualTo((int)native[2]);
        await Assert.That(system.Calls).IsEqualTo((int)native[3]);
        await Compare(candidate, native[4..], 1e-12);
        if (result.HasSolution)
            await Assert.That(result.Residual).IsLessThan(1e-12);
        if (scenario is "initial-refused" or "replay-refused")
            await Assert.That(double.IsNaN(result.Residual)).IsTrue();
    }

    /// <summary>Checks centered and clamped finite differences, including transactional refusal.</summary>
    [Test]
    [Arguments("jacobian-centered")]
    [Arguments("jacobian-one-sided")]
    [Arguments("jacobian-no-spacing")]
    public async Task Should_match_the_native_finite_difference_stencil(string scenario)
    {
        var native = await Read(scenario);
        var matrix = new DenseMatrix(2, 2, [7, 7, 7, 7]);
        double[] point = [.25, 0];
        ParameterDomain? domain = scenario switch
        {
            "jacobian-one-sided" => new([new(0, 1), new(0, 1)]),
            "jacobian-no-spacing" => new([new(0, 1), new(0, 0)]),
            _ => null,
        };
        var evaluator = new EquationSet("cubic-analytic");
        var computed = NumericalJacobian.TryCompute(evaluator.Evaluate, point, matrix, domain);
        await Assert.That(computed).IsEqualTo(native[0] == 1);
        var coefficients = new double[4];
        matrix.CopyTo(coefficients);
        // Rust writes completed columns before a collapsed stencil. The managed API commits all columns together.
        await Compare(coefficients, computed ? native[1..5] : [7, 7, 7, 7], 2e-10);
        if (!computed)
            await Assert.That(native[1] != 7).IsTrue();
        await Compare(point, native[5..], 0);
    }

    /// <summary>Checks ordinary clamping alongside periodic wrap and movement below the counter tolerance.</summary>
    [Test]
    public async Task Should_match_the_native_mixed_parameter_clamp()
    {
        var native = await Read("clamp-periodic");
        var domain = new ParameterDomain([new(0, 1), new(-2, 2), new(0, 1)], [false, true, false]);
        double[] point = [-.5, 6.5, 1 + 5e-13];
        int[] hits = [1, 2, 3];
        var changed = domain.Clamp(point, point, hits);
        await Assert.That(changed).IsEqualTo(native[0] == 1);
        await Compare(point, native[1..4], 0);
        await Compare([hits[0], hits[1], hits[2]], native[4..], 0);
    }

    private static async Task<double[]> Read(string scenario)
    {
        var native = await SolidCoreReference.ReadObservations("multivariate_and_solutions",
            "TEDTOOLKIT_MULTIVARIATE_AND_SOLUTIONS_REFERENCE");
        return native[scenario];
    }

    private static async Task Compare(double[] actual, double[] expected, double tolerance)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance);
    }

    private sealed class EquationSet(string scenario)
    {
        public int Calls { get; private set; }

        public bool Evaluate(ReadOnlySpan<double> x, Span<double> f, DenseMatrix? jacobian, ParameterDomain? domain,
            out LocalSystemEvaluation evaluation)
        {
            Calls++;
            evaluation = default;
            var p = x[0];
            var q = x.Length > 1 ? x[1] : 0;
            if (scenario == "initial-refused" || scenario == "replay-refused" && Calls == 4 ||
                p == 1 && (scenario == "scaled-refused" && q < .25 || scenario == "clamped-refused" && q >= .25))
            {
                f.Clear();
                return false;
            }

            switch (scenario)
            {
                case "singular-jacobian":
                    f[0] = p + q - 1;
                    f[1] = -2;
                    SetJacobian(jacobian, 1, 1, 0, 0);
                    break;
                case "scaled-jacobian":
                    f[0] = p * p - 1;
                    f[1] = q - 4;
                    SetJacobian(jacobian, 2 * p, 0, 0, 1);
                    break;
                case "scaled-refused":
                case "clamped-refused":
                    f[0] = p - 3;
                    f[1] = q - .5;
                    SetJacobian(jacobian, 1, 0, 0, 1);
                    break;
                case "replay-refused":
                    f[0] = p * p * p - 2 * p + 2;
                    if (jacobian is not null)
                        jacobian[0, 0] = 3 * p * p - 2;
                    break;
                default:
                    f[0] = -1 + 4 * p + q + .5 * p * p * p;
                    f[1] = -2 + p + 3 * q + .25 * q * q * q;
                    if (scenario == "cubic-difference" && jacobian is not null)
                        return NumericalJacobian.TryCompute(Evaluate, x, jacobian);
                    SetJacobian(jacobian, 4 + 1.5 * p * p, 1, 1, 3 + .75 * q * q);
                    break;
            }
            return true;
        }

        private static void SetJacobian(DenseMatrix? matrix, double xx, double xy, double yx, double yy)
        {
            if (matrix is null)
                return;
            matrix[0, 0] = xx;
            matrix[0, 1] = xy;
            matrix[1, 0] = yx;
            matrix[1, 1] = yy;
        }
    }
}
