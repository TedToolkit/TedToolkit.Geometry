// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Mirrors the solve cases in geom/matrix.rs and compares the scalar solve entry points.

namespace TedToolkit.Geometry.Tests;

internal sealed class NumericSolverParityTests
{
    /// <summary>Compares the three native linear solve regressions, including a replaced pivot.</summary>
    [Test]
    [Arguments("lu-regular")]
    [Arguments("lu-pivot-replacement")]
    [Arguments("lu-three")]
    public async Task Should_solve_the_native_linear_system(string name)
    {
        var expected = await Read(name);
        var (matrix, right) = name switch
        {
            "lu-regular" => (new DenseMatrix(2, 2, [1, 2, 2, 2]), new double[] { 4, 6 }),
            "lu-pivot-replacement" => (new DenseMatrix(2, 2, [1, 1, 2, 2]), new double[] { 4, 6 }),
            _ => (new DenseMatrix(3, 3, [1, 1, 2, 2, 4, -3, 3, 6, -5]), new double[] { 9, 1, 0 }),
        };
        var solution = new double[right.Length];
        var status = matrix.Solve(right, solution);
        await Assert.That(status).IsEqualTo(expected[0] == 1
            ? LinearSolveStatus.RegularizedPivot : LinearSolveStatus.Success);
        await Compare(solution, expected[1..]);
        if (status == LinearSolveStatus.Success)
            await Compare(matrix.Multiply(solution), right);
    }

    /// <summary>Checks the ascending eigenvalues, signed basis and rotation count of the Jacobi solve.</summary>
    [Test]
    public async Task Should_match_the_native_jacobi_eigensystem()
    {
        var expected = await Read("eigensystem");
        var matrix = new DenseMatrix(3, 3, [4, 1, 2, 1, 7, -1, 2, -1, 3]);
        var success = matrix.TryGetSymmetricEigensystem(out var eigenvalues, out var vectors, out var rotations);
        await Assert.That(success).IsTrue();
        await Assert.That(rotations).IsEqualTo((int)expected[0]);
        await Compare(eigenvalues, expected[1..4]);
        var coefficients = new double[9];
        vectors!.CopyTo(coefficients);
        await Compare(coefficients, expected[4..]);
    }

    /// <summary>Compares the singular spectrum of a tall matrix independently of factor order.</summary>
    [Test]
    public async Task Should_match_the_native_singular_values()
    {
        var expected = await Read("svd");
        var matrix = new DenseMatrix(4, 2, [2, 1, 1, -1, 4, 2, 3, 5]);
        var success = matrix.TryFactorSvd(out var decomposition);
        await Assert.That(success).IsTrue();
        var values = decomposition!.SingularValues.ToArray();
        Array.Sort(values);
        await Compare(values, expected);
    }

    /// <summary>Compares unconstrained Newton, a refused endpoint and a wrapped periodic root.</summary>
    [Test]
    [Arguments("newton", 1d)]
    [Arguments("newton-retry", 0d)]
    [Arguments("newton-periodic", .01d)]
    public async Task Should_find_the_native_newton_candidate(string name, double start)
    {
        var expected = await Read(name);
        var solver = new LocalSolver1d(Evaluate);
        ParameterInterval? interval = name switch
        {
            "newton-retry" => new(0, 2),
            "newton-periodic" => new(0, Math.Tau),
            _ => null,
        };
        var solved = solver.Solve(start, 1e-11, interval, periodic: name == "newton-periodic");
        await Assert.That(solved.HasSolution).IsEqualTo(expected[0] == 1);
        await Compare([solved.Parameter, solved.Value], expected[1..]);

        bool Evaluate(double t, bool signalErrors, out LocalFunctionSample sample)
        {
            sample = name switch
            {
                "newton-retry" => new(t - .7, 1),
                "newton-periodic" => new(Math.Sin(t + .1), Math.Cos(t + .1)),
                _ => new(t * t - 2, 2 * t),
            };
            return name != "newton-retry" || t != 0;
        }
    }

    /// <summary>Compares a signed bracket whose negative endpoint has the greater parameter.</summary>
    [Test]
    public async Task Should_match_the_native_reversed_bisection_bracket()
    {
        var expected = await Read("bisection");
        var solver = new LocalSolver1d(static (double t, bool _, out LocalFunctionSample sample) =>
        {
            sample = new(2 - t * t, -2 * t);
            return true;
        });
        var solved = solver.SolveByBisection(2, -2, 1, 1, 64);
        await Assert.That(solved.HasSolution).IsTrue();
        await Compare([solved.Parameter, solved.Value], expected);
    }

    /// <summary>Compares the Brent extremum parameter and the original function value for both signs.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_native_brent_extremum(bool maximize)
    {
        var expected = await Read(maximize ? "brent-max" : "brent-min");
        var sign = maximize ? -1 : 1;
        var solver = new LocalSolver1d((double t, bool _, out LocalFunctionSample sample) =>
        {
            var x = t - .4;
            sample = new(sign * (x * x - 3), sign * 2 * x);
            return true;
        });
        var solved = solver.SolveByBrent(-1, .2, 2, 1e-10, maximize);
        await Assert.That(solved.HasSolution).IsTrue();
        // The native maximum reports the signed minimization objective.
        await Assert.That(expected[1]).IsEqualTo(sign * expected[2]);
        await Compare([solved.Parameter, solved.Value], [expected[0], expected[2]]);
    }

    private static async Task<double[]> Read(string name)
    {
        var native = await SolidCoreReference.ReadObservations("numeric_solvers", "TEDTOOLKIT_NUMERIC_SOLVERS_REFERENCE");
        return native[name];
    }

    private static async Task Compare(double[] actual, double[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-11 + 1e-12 * Math.Abs(expected[i]));
    }
}
