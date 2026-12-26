// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays projected culling, branch traversal, WR-21 and item indexing in SolidCore.

namespace TedToolkit.Geometry.Tests;

internal sealed class GlobalSpatialSearchParityTests
{
    /// <summary>Compares decisions for projected extrema around their attainable limits.</summary>
    [Test]
    [Arguments("projected-small", .5d)]
    [Arguments("projected-unit", 1d)]
    [Arguments("projected-large", 2d)]
    [Arguments("projected-reversed", -2d)]
    public async Task Should_prune_in_the_same_units_as_the_projected_objective(string scenario, double scale)
    {
        var expected = await Read(scenario);
        var solver = new GlobalSolver<object>();
        var first = Leaf(new(default(Point3d)));
        var second = Leaf(new(new(2, 0, 7), new(4, 0, 7)));
        var projection = PlaneProjection3d.Parallel(default, new(0, 0, scale));
        var q = scale * scale;
        var min = GlobalSearchMode.ProjectedMinimize;
        var max = GlobalSearchMode.ProjectedMaximize;
        (GlobalSearchMode Mode, double Value, double Tolerance)[] cases =
        [
            (min, 2.5 * q, 0), (min, 1.5 * q, 0), (max, 3.5 * q, 0), (max, 4.5 * q, 0),
            (min, 2 * q - .0625, .125), (min, 2 * q - .25, .125),
            (max, 4 * q + .0625, .125), (max, 4 * q + .25, .125),
        ];
        await Assert.That(expected.Length).IsEqualTo(cases.Length);
        for (var i = 0; i < cases.Length; i++)
        {
            var (mode, value, tolerance) = cases[i];
            var options = new GlobalSearchOptions(mode, tolerance, value * value, Projection: projection);
            var candidates = solver.FindCandidateBranches([first, second], options);
            await Assert.That(candidates.Count).IsEqualTo((int)expected[i]);
        }
    }

    /// <summary>Checks the perspective projection of separate points and a point within a larger box.</summary>
    [Test]
    public async Task Should_cull_perspective_pairs_using_each_bounds_own_sphere()
    {
        var expected = await Read("perspective");
        var point = new Bounds3d(new Point3d(1.75, 0, 2));
        var separate = new Bounds3d(new Point3d(3, 0, 2));
        var contains = new Bounds3d(new(0, 0, 2), new(2, 0, 2));
        var view = PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default);
        var options = new GlobalSearchOptions(GlobalSearchMode.PerspectiveIntersect, Projection: view);
        var solver = new GlobalSolver<object>();
        (Bounds3d A, Bounds3d B)[] cases =
            [(point, separate), (separate, point), (point, contains), (contains, point), (point, point)];
        var counts = cases.Select(pair => (double)solver.FindCandidateBranches([Leaf(pair.A), Leaf(pair.B)], options).Count)
            .ToArray();
        await Compare(counts, expected);
    }

    /// <summary>Compares leaf choices, visit order, and the starting distance bound.</summary>
    [Test]
    [Arguments("traverse-intersect", GlobalSearchMode.Intersect, 1.5d, false)]
    [Arguments("traverse-min", GlobalSearchMode.MinimizeDistance, 5d, false)]
    [Arguments("traverse-max", GlobalSearchMode.MaximizeDistance, 5d, false)]
    [Arguments("traverse-three", GlobalSearchMode.Intersect, 0d, true)]
    public async Task Should_visit_the_same_leaf_tuples_in_order(string scenario, GlobalSearchMode mode, double shift, bool third)
    {
        var expected = await Read(scenario);
        var solver = new GlobalSolver<Number>();
        var first = SplitTree(0);
        var second = SplitTree(shift);
        SpatialTree<Number>[] trees = third ? [first, second, SplitTree(.5)] : [first, second];
        var observed = new List<double> { double.NaN };
        solver.Traverse(trees, new(mode), (branch, bound) =>
        {
            observed[0] = bound;
            foreach (var node in branch)
                observed.Add(node.Data!.Value);
            return default;
        });
        await Compare(observed, expected);
    }

    [Test]
    [Arguments(GlobalSearchMode.MaximizeDistance, false)]
    [Arguments(GlobalSearchMode.MaximizeDistance, true)]
    [Arguments(GlobalSearchMode.DirectedMaximize, false)]
    [Arguments(GlobalSearchMode.DirectedMaximize, true)]
    [Arguments(GlobalSearchMode.ProjectedMaximize, false)]
    [Arguments(GlobalSearchMode.ProjectedMaximize, true)]
    public async Task Should_reset_every_native_maximum_from_the_unresolved_objective(GlobalSearchMode mode, bool explicitSentinel)
    {
        // geom/global_solver.rs::every_maximising_operation_resets_a_big_best_answer.
        // The projection and directed axes here satisfy the public solver's axis contract.
        var options = new GlobalSearchOptions(mode, InitialBestSquared: explicitSentinel ? 1e20 : null,
            Projection: PlaneProjection3d.Parallel(default, new(0, 0, 1)), Direction: new(1, 0, 0));
        await CheckStartingBound(options, 0);
        await CheckStartingBound(options with { InitialBestSquared = 4 }, 4);
    }

    [Test]
    public async Task Should_retain_the_signed_3d_objective_category()
    {
        var options = new GlobalSearchOptions(GlobalSearchMode.SignedDirectedMaximize3d);
        await CheckStartingBound(options, 1e20);
        await CheckStartingBound(options with { InitialBestSquared = -4 }, -4);
    }

    [Test]
    [Arguments(true, false)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    [Arguments(false, true)]
    public async Task Should_visit_the_children_of_the_split_rayfire_tree_in_projected_order(bool splitRay, bool reverseChildren)
    {
        // geom/global_solver.rs::a_rayfire_split_reads_the_split_trees_children.
        var split = SplitTree(splitRay ? 0 : 3, reverseChildren);
        var leaf = SpatialTree<Number>.FromHierarchy(splitRay
            ? new(new(new(3, 0, 0), new(4, 1, 1)), new(3))
            : new(new(default(Point3d)), new(3)));
        SpatialTree<Number>[] trees = splitRay ? [split, leaf] : [leaf, split];
        await CheckRayOrder(trees, splitRay ? 0 : 1, GlobalSearchOptions.UnresolvedObjective);
    }

    [Test]
    public async Task Should_order_the_ray_children_from_the_ray_origin_at_a_distant_target()
    {
        // From the target's minimum corner the two child midpoint parameters would
        // round to the same value. From the ray's own origin the order is resolved.
        var ray = SplitTree(0, reverseChildren: true);
        var target = SpatialTree<Number>.FromHierarchy(new(
            new(new(1e17, 0, 0), new(1e17 + 32, 1, 1)), new(3)));
        await CheckRayOrder([ray, target], 0, 1e36);
    }

    private static async Task CheckStartingBound(GlobalSearchOptions options, double expected)
    {
        var accumulator = new GlobalSolutionAccumulator(options);
        await Assert.That(accumulator.BestSquared).IsEqualTo(expected);
        var observed = new List<double>();
        new GlobalSolver<Number>().Traverse([SplitTree(0), SplitTree(5)], options, (_, bound) =>
        {
            observed.Add(bound);
            return default;
        });
        await Assert.That(observed.Count).IsEqualTo(4);
        await Assert.That(observed.All(bound => bound == expected)).IsTrue();
    }

    private static async Task CheckRayOrder(SpatialTree<Number>[] trees, int splitIndex, double initialBound)
    {
        var visited = new List<int>();
        var options = new GlobalSearchOptions(GlobalSearchMode.RayIntersection, InitialBestSquared: initialBound,
            Direction: new(1, 0, 0));
        new GlobalSolver<Number>().Traverse(trees, options, (branch, _) =>
        {
            visited.Add(branch[splitIndex].Data!.Value);
            return default;
        });
        await Assert.That(visited.SequenceEqual([1, 2])).IsTrue();
    }

    /// <summary>Checks all three maximum search modes with opposite witness arrival orders and an exact objective tie.</summary>
    [Test]
    public async Task Should_keep_the_larger_duplicate_maximum()
    {
        var expected = await Read("duplicate-maxima");
        var owner = new object();
        var interior = Candidate(.42578125, .50001);
        var boundary = Candidate(.425781242, .5);
        var tie = Candidate(.42578125, .50002);
        var observed = new List<double>();
        foreach (var mode in new[] { GlobalSearchMode.MaximizeDistance, GlobalSearchMode.DirectedMaximize,
                     GlobalSearchMode.ProjectedMaximize })
        foreach (var order in new[] { new[] { interior, boundary, tie }, new[] { boundary, interior, tie } })
        {
            var accumulator = new GlobalSolutionAccumulator(new(mode, 1e-5, 0));
            foreach (var candidate in order)
                accumulator.Add(candidate, SolutionSortKey.Value);
            var best = accumulator.Solutions[0].Start;
            observed.AddRange([accumulator.Solutions.Count, best.Value, best.Parameters[0], accumulator.BestSquared]);
        }
        await Compare(observed, expected);

        SolverSolution Candidate(double value, double parameter) =>
            new(SolverSolutionKind.Point, new(value, [parameter]), objects: [new(owner, [new(0, 1)])]);
    }

    /// <summary>Checks a subdivided index and queries on both intersecting and disjoint extents.</summary>
    [Test]
    public async Task Should_index_the_native_bounded_items()
    {
        var expected = await Read("spatial-index");
        var tree = new SpatialTree<Number>(new(default, new(10, 10, 10)));
        for (var i = 0; i < 30; i++)
        {
            var x = i * .3;
            tree.Add(new(new(x, 0, 0), new(x + .1, .1, .1)), new(i));
        }
        var items = tree.Query(new(default, new(.35, 1, 1))).Select(entry => (double)entry.Item!.Value).Order();
        await Compare([tree.Nodes.Count, tree.EnumerateEntries().Count(),
            tree.Intersects(new(default, new(1, 1, 1))) ? 1 : 0,
            tree.Intersects(new(new(20, 20, 20), new(21, 21, 21))) ? 1 : 0, .. items], expected);
    }

    /// <summary>Checks the rebuilt extent and reinsertion of previous items, including an extent-only enlargement.</summary>
    [Test]
    public async Task Should_rebuild_the_index_with_the_native_margin()
    {
        var expected = await Read("spatial-grow");
        var unit = new Bounds3d(default, new(1, 1, 1));
        var tree = new SpatialTree<Number>(unit);
        tree.Add(unit, new(1), SpatialNodeGeometry.LineSegment);
        tree.Add(new(new(5, 5, 5), new(6, 6, 6)), new(2), SpatialNodeGeometry.LineSegment);
        var root = tree.Root!;
        var before = tree.EnumerateEntries().Count();
        tree.EnsureContains(new(new(-9, -9, -9), default));
        await Compare([root.Geometry == SpatialNodeGeometry.LineSegment ? 1 : 0, before, .. Coordinates(root.Bounds),
            tree.EnumerateEntries().Count()], expected);
    }

    /// <summary>Checks extension by reference identity, and removal using the original query extent.</summary>
    [Test]
    public async Task Should_extend_an_indexed_item_and_remove_it_once()
    {
        var expected = await Read("spatial-extend-and-remove");
        var unit = new Bounds3d(default, new(1, 1, 1));
        var tree = new SpatialTree<Number>(new(default, new(10, 10, 10)));
        var item = new Number(7);
        tree.Add(unit, item);
        tree.Add(new(new(.5, .5, .5), new(2, 2, 2)), item);
        var entries = tree.EnumerateEntries().ToArray();
        await Compare([entries.Length, .. Coordinates(entries[0].Bounds), tree.Remove(unit, item) ? 1 : 0,
            tree.Remove(unit, item) ? 1 : 0, tree.EnumerateEntries().Count()], expected);
    }

    private static SpatialTree<object> Leaf(Bounds3d bounds) => SpatialTree<object>.FromHierarchy(new(bounds));

    private static SpatialTree<Number> SplitTree(double x, bool reverseChildren = false)
    {
        var first = new SpatialTreeNode<Number>(new(new(x, 0, 0), new(x + 1, 1, 1)), new(1));
        var second = new SpatialTreeNode<Number>(new(new(x + 1, 0, 0), new(x + 2, 1, 1)), new(2));
        return SpatialTree<Number>.FromHierarchy(reverseChildren
            ? SpatialTreeNode<Number>.Join(second, first) : SpatialTreeNode<Number>.Join(first, second));
    }

    private static double[] Coordinates(Bounds3d bounds) =>
        [bounds.Min.X, bounds.Min.Y, bounds.Min.Z, bounds.Max.X, bounds.Max.Y, bounds.Max.Z];

    private static async Task<double[]> Read(string scenario)
    {
        var native = await SolidCoreReference.ReadObservations("spatial_search", "TEDTOOLKIT_SPATIAL_SEARCH_REFERENCE");
        return native[scenario];
    }

    private static async Task Compare(IReadOnlyList<double> actual, double[] expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-14);
    }

    private sealed record Number(int Value);
}
