// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors SmSolutionArray::SelfTest in USD BRep v1.0.2 and observes the shared accumulator.

using static TedToolkit.Geometry.SolutionSortKey;

namespace TedToolkit.Geometry.Tests.SolutionListTests;

internal sealed class SelfTestTests
{

    private static Dictionary<string, double[]> Observe()
    {
        var observations = new Dictionary<string, double[]>();
        SolutionEndpoint initial = default;
        var endpoint = new SolutionEndpoint(7, [1, 2, 3]);
        var assigned = endpoint;
        observations["self.endpoint"] = [initial.Value, initial.Parameters.Length, initial.Parameters.Length,
            Flag(initial.IsApproximatelyEqualTo(endpoint)), Flag(assigned.IsApproximatelyEqualTo(endpoint))];

        var owner = new object();
        var another = new object();
        var unknown = new SolverSolution(SolverSolutionKind.Unknown, new(4, [1, 2, 3]), new(7, [4, 5, 6]), [new(owner, [])]);
        var copy = unknown;
        var defaultSolution = new SolverSolution();
        observations["self.solution"] =
            [(int)defaultSolution.Kind, defaultSolution.Start.Parameters.Length, defaultSolution.Objects.Length,
                defaultSolution.Start.Value, defaultSolution.End.Value,
                Flag(defaultSolution.IsApproximatelyEqualTo(unknown)), Flag(copy.IsApproximatelyEqualTo(unknown))];
        var original = new SolutionList();
        var reserved = new SolutionList(3);
        observations["self.list"] = [original.Count, original.Capacity, reserved.Count, reserved.Capacity];
        original.Add(unknown);
        original.Add(Point(7, [4, 5, 6], owner));
        original.Add(Point(11, [7, 8, 9], another));
        var initiallyEqual = original.IsApproximatelyEqualTo(reserved);
        reserved.AddRange(original);
        var copied = new SolutionList(original);
        observations["self.copies"] = [Flag(initiallyEqual), Flag(original.IsApproximatelyEqualTo(reserved)),
            Flag(original.IsApproximatelyEqualTo(copied))];

        var directed = Range(0.001, 0.001, [0, 10, 3], [10, 0, 3]);
        observations["classify.range"] =
        [
            (int)directed.ClassifyEnd(Point(0.001, [0, 10, 3])),
            (int)directed.ClassifyEnd(Point(0.001, [10, 0, 3])),
            (int)directed.ClassifyEnd(Point(0.001, [5, 5, 3])),
            (int)directed.ClassifyEnd(Point(0.001, [-1, 11, 3])),
            (int)directed.ClassifyEnd(Point(0.001, [12, -2, 3])),
            (int)directed.ClassifyEnd(Point(0.001, [5, 15, 3])),
            (int)directed.ClassifyEnd(Point(0.001, [5, 5, 4])),
            (int)directed.ClassifyEnd(Point(0.01, [0, 10, 3])),
            (int)directed.ClassifyEnd(Range(0.001, 0.001, [0, 10, 3], [10, 0, 3]), useEnd: true),
        ];

        var single = Point(0, [3, 2]);
        observations["classify.point"] =
        [
            (int)single.ClassifyEnd(Point(0, [3, 2])),
            (int)single.ClassifyEnd(Point(0, [2, 5])),
            (int)single.ClassifyEnd(Point(0, [4, 0])),
            (int)single.ClassifyEnd(Point(0, [3, 1])),
            (int)single.ClassifyEnd(Point(0.02, [3, 2])),
        ];

        var zero = Point(0, [0]);
        var near = Point(2e-7, [5e-11]);
        var opposite = Point(-1e-7, [5e-11]);
        var far = Point(0, [2e-10]);
        var comparison = new ComparisonProbe();
        observations["duplicates.near"] =
            [Flag(zero.IsSameSolution(near)), Flag(near.IsSameSolution(zero)), .. comparison.Observe(near, zero)];
        observations["duplicates.signed"] = comparison.Observe(opposite, zero);
        observations["duplicates.tie"] = comparison.Observe(zero, Point(0, [0]));
        observations["duplicates.parameters"] = comparison.Observe(far, zero);
        observations["duplicates.owner"] = comparison.Observe(Point(0, [1], owner), Point(0, [1], another));
        observations["duplicates.structure"] = comparison.Observe(Point(0, [1, 2]), zero);

        SolverSolution[] sortInputs =
            [Point(3, [2, 0]), Point(1, [1, 4]), Point(2, [1, 2]), Point(1, [1.0000001, 1]), Point(1, [-2, 7]), Point(1, [-2, 3])];
        foreach (var key in Enum.GetValues<SolutionSortKey>())
        {
            var array = new SolutionList();
            var global = new GlobalSolutionAccumulator();
            foreach (var item in sortInputs)
            {
                array.AddSorted(item, key);
                global.Add(item, key);
            }
            observations[$"list.sort.{(int)key}"] = Describe(array, 0);
            observations[$"global.sort.{(int)key}"] = Describe(global.Solutions, global.BestSquared);
        }

        var list = new SolutionList();
        list.AddSorted(Point(4e-8, [1]), FirstParameter);
        var rejected = list.AddSorted(Point(2e-8, [1]), FirstParameter);
        var unresolved = list.AddSorted(Point(1e20, [2]), FirstParameter);
        observations["list.duplicate-replaced"] = [Flag(rejected is null), Flag(unresolved is null), list[0].Start.Value];
        list.Clear();
        list.AddRange([Point(0, [1, 10]), Point(0, [1, 11]), Point(0, [1, 12]), Point(0, [2, 10])]);
        list.RemoveDuplicateParameters();
        observations["list.seam-scan"] = Describe(list, 0);

        var left = Range(0.01, 0.01, [0.1], [0.5]);
        var right = Range(0.01, 0.01, [0.5], [0.8]);
        var overlap = Range(0.02, 0.02, [0.2], [0.6]);
        Accumulate("range.contiguous", GlobalSearchMode.Find, FirstParameter, [left, right, overlap]);
        Accumulate("range.contiguous-disabled", GlobalSearchMode.Find, FirstParameter, [left, right, overlap], combine: false);
        Accumulate("range.reverse", GlobalSearchMode.Find, FirstParameter,
            [Range(0, 0, [0, 1], [1, 0]), Range(0, 0, [1, 0], [2, -1]), Range(0, 0, [0.25, -1], [1.1, -2])]);
        Accumulate("range.tight-point", GlobalSearchMode.Intersect, FirstParameter, [left, Point(0.0001, [0.3])]);
        Accumulate("range.loose-point", GlobalSearchMode.Intersect, FirstParameter, [left, Point(2, [0.3])]);
        Accumulate("range.point-before", GlobalSearchMode.Intersect, Value, [left, Point(0.0001, [0.3])]);
        Accumulate("range.owner", GlobalSearchMode.Find, FirstParameter,
            [Range(0, 0, [0.1], [0.5], owner), Range(0, 0, [0.1], [0.5], another), Point(0, [0.25], owner)]);
        Accumulate("global.duplicate", GlobalSearchMode.Find, FirstParameter, [zero, near, opposite, far]);
        Accumulate("global.min", GlobalSearchMode.MinimizeDistance, Value,
            [Point(5, [0]), Point(5.01, [1]), Point(7, [2]), Point(4.99, [3]), Point(1, [4])], tolerance: 0.1);
        Accumulate("global.max", GlobalSearchMode.MaximizeDistance, Value,
            [Point(5, [0]), Point(4.99, [1]), Point(3, [2]), Point(5.01, [3]), Point(7, [4])], tolerance: 0.1);
        Accumulate("global.signed", GlobalSearchMode.SignedDirectedMinimize3d, Value,
            [Point(-4, [0]), Point(2, [1]), Point(3, [2]), Point(-2, [3]), Point(5, [4])], tolerance: 0.1);
        Accumulate("global.single", GlobalSearchMode.Find, FirstParameter,
            [Point(0, [4]), Point(0, [2]), Point(0, [3]), Point(1e20, [1])], singleAnswer: true);

        var limited = new GlobalSolutionAccumulator();
        for (var i = 0; i < 99; i++)
            limited.Add(Point(0, [i]), FirstParameter);
        limited.Add(Range(0, 0, [-1], [100]), FirstParameter);
        observations["range.merge-limit"] =
            [limited.Solutions.Count, (int)limited.Solutions[0].Kind, limited.Solutions[^1].Start.Parameters[0]];
        return observations;

        void Accumulate(string name, GlobalSearchMode mode, SolutionSortKey key, ReadOnlySpan<SolverSolution> entries,
            double tolerance = 0, bool combine = true, bool singleAnswer = false)
        {
            var accumulator = new GlobalSolutionAccumulator(new(Mode: mode, Tolerance: tolerance), keepSingle: singleAnswer);
            for (var i = 0; i < entries.Length; i++)
            {
                accumulator.Add(entries[i], key, combine);
                observations[$"{name}.{i + 1}"] = Describe(accumulator.Solutions, accumulator.BestSquared);
            }
        }
    }

    private static SolverSolution Point(double value, ReadOnlySpan<double> parameters, object? owner = null) =>
        new(SolverSolutionKind.Point, new(value, parameters), objects: owner is null ? [] : [new(owner, [])]);

    private static SolverSolution Range(double firstValue, double lastValue, ReadOnlySpan<double> first,
        ReadOnlySpan<double> last, object? owner = null) =>
        new(SolverSolutionKind.Range, new(firstValue, first), new(lastValue, last), owner is null ? [] : [new(owner, [])]);

    private static double[] Describe(IReadOnlyList<SolverSolution> solutions, double bound)
    {
        List<double> observations = [solutions.Count, bound];
        foreach (var item in solutions)
        {
            observations.AddRange([(int)item.Kind, item.Start.Parameters.Length, item.Objects.Length, item.Start.Value, item.End.Value]);
            for (var i = 0; i < item.Start.Parameters.Length; i++)
            {
                observations.Add(item.Start.Parameters[i]);
                observations.Add(i < item.End.Parameters.Length ? item.End.Parameters[i] : 0);
            }
        }

        return [.. observations];
    }

    private static double Flag(bool value) => value ? 1 : 0;

    private sealed class ComparisonProbe : GlobalSolutionAccumulator
    {
        public double[] Observe(SolverSolution incoming, SolverSolution existing)
        {
            var relationship = CompareSolutions(incoming, existing, out var preferred);
            return [(int)relationship, ReferenceEquals(preferred, incoming) ? 1 : ReferenceEquals(preferred, existing) ? 2 : 0];
        }
    }
}
