// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays sorted insertion and endpoint classification in geom/solution_array.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class SolutionArrayParityTests
{
    /// <summary>Checks insertion indices, rejected values, and final parameter order.</summary>
    [Test]
    [Arguments("sort-value", SolutionSortKey.Value)]
    [Arguments("sort-parameters", SolutionSortKey.Parameters)]
    [Arguments("sort-tie", SolutionSortKey.ValueThenParameters)]
    [Arguments("sort-replace", SolutionSortKey.FirstParameter)]
    public async Task Should_match_native_sorted_insertion(string scenario, SolutionSortKey key)
    {
        var native = await Read(scenario);
        (double Value, double[] Parameters)[] inputs = scenario switch
        {
            "sort-value" => [(3, [3]), (1, [1]), (2, [2]), (5, [5]), (2 + 1e-7, [2]), (1e20, [0])],
            "sort-parameters" => [(0, [1, 5]), (0, [1, 2]), (0, [.5, 9]), (0, [1, 3])],
            "sort-tie" => [(1, [2]), (1, [1]), (.5, [9])],
            _ => [(4e-8, [1]), (2e-8, [1])],
        };
        var list = new SolutionList();
        var observed = new List<double>();
        foreach (var (value, coordinates) in inputs)
            observed.Add(list.AddSorted(Point(value, coordinates), key) ?? -1);
        foreach (var solution in list)
        {
            observed.Add(solution.Start.Value);
            observed.Add(solution.Start.Parameters[0]);
            observed.Add(solution.Start.Parameters.Length > 1 ? solution.Start.Parameters[1] : 0);
        }
        await Compare(observed, native);
    }

    /// <summary>Checks range endpoints with one reversed and one constant parameter axis.</summary>
    [Test]
    public async Task Should_match_native_directed_range_classification()
    {
        var native = await Read("classify-range");
        var range = new SolverSolution(SolverSolutionKind.Range, new(0, [2, 1, 3]), new(0, [1, 2, 3]));
        double[][] points =
        [
            [3, 0, 3], [2, 1, 3], [1.5, 1.5, 3], [1, 2, 3], [.5, 2.5, 3],
            [1.5, 1.5, 4], [2, 2, 3], [2, 1.5, 3], [1.5, 1, 3],
        ];
        var observed = points.Select(coordinates => (double)range.ClassifyEnd(Point(0, coordinates))).ToList();
        observed.Add((double)range.ClassifyEnd(range, useEnd: true));
        await Compare(observed, native);
    }

    /// <summary>Checks classification of points with matching and differing coordinates or values.</summary>
    [Test]
    public async Task Should_match_native_point_classification()
    {
        var native = await Read("classify-point");
        var sample = Point(0, [1, 2]);
        SolverSolution[] others = [Point(0, [1, 2]), Point(0, [.5, 2]), Point(0, [1.5, 2]),
            Point(0, [1, 3]), Point(1, [1, 2])];
        await Compare(others.Select(other => (double)sample.ClassifyEnd(other)).ToArray(), native);
    }

    /// <summary>Checks duplicate tolerance derived from an owner's domain and the replacement witness.</summary>
    [Test]
    public async Task Should_match_native_domain_scaled_duplicates()
    {
        var native = await Read("bound-duplicate");
        var owner = new object();
        var first = Bound(owner, 4e-8, 2);
        var replacement = Bound(owner, 2e-8, 2.0005);
        var far = Bound(owner, 0, 2.0015);
        var different = Bound(new object(), 0, 2);
        var list = new SolutionList();
        list.AddSorted(first, SolutionSortKey.FirstParameter);
        var duplicate = list.AddSorted(replacement, SolutionSortKey.FirstParameter);
        await Compare([first.IsSameSolution(replacement) ? 1 : 0, first.IsSameSolution(far) ? 1 : 0,
            first.IsSameSolution(different) ? 1 : 0, duplicate is null ? 1 : 0,
            list[0].Start.Parameters[0], list[0].Start.Value], native);

        static SolverSolution Bound(object identity, double value, double parameter) =>
            new(SolverSolutionKind.Point, new(value, [parameter]), objects: [new(identity, [new(0, 10)])]);
    }

    private static SolverSolution Point(double value, double[] parameters) =>
        new(SolverSolutionKind.Point, new(value, parameters));

    private static async Task<double[]> Read(string scenario)
    {
        var native = await SolidCoreReference.ReadObservations("multivariate_and_solutions",
            "TEDTOOLKIT_MULTIVARIATE_AND_SOLUTIONS_REFERENCE");
        return native[scenario];
    }

    private static async Task Compare(IReadOnlyList<double> actual, double[] expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]);
    }
}
