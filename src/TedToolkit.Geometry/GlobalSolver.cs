// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmGlobalSolver.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Traverses branches in one to three spatial hierarchies and calls a local solver on surviving node tuples.</summary>
/// <typeparam name="T">The reference type used for each spatial hierarchy's node data.</typeparam>
/// <remarks>Each tree and its node data must remain stable during traversal.</remarks>
public partial class GlobalSolver<T> where T : class
{
    /// <summary>Collects surviving tuples in traversal order, keeping a separate snapshot of each tuple.</summary>
    public IReadOnlyList<SpatialTreeNode<T>[]> FindCandidateBranches(
        ReadOnlySpan<SpatialTree<T>> trees, GlobalSearchOptions options = default)
    {
        var candidates = new List<SpatialTreeNode<T>[]>();
        Traverse(trees, options, (branch, _) =>
        {
            candidates.Add(branch.ToArray());
            return default;
        });
        return candidates.AsReadOnly();
    }

    /// <summary>Visits surviving branches in depth-first order and applies each local solve result before visiting later branches.</summary>
    /// <param name="trees">One to three non-null hierarchies. An empty hierarchy yields no visits.</param>
    /// <param name="options">The spatial rejection and ordering rules for this traversal.</param>
    /// <param name="solveLocally">Receives the current tuple and objective bound and can request more subdivision or update the bound.</param>
    /// <exception cref="ArgumentException">The search options are incompatible with the tree count or contain invalid values.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="solveLocally"/> is null.</exception>
    /// <exception cref="InvalidOperationException">Subdivision was requested with no valid child pair.</exception>
    public void Traverse(
        ReadOnlySpan<SpatialTree<T>> trees,
        GlobalSearchOptions options,
        Func<ReadOnlySpan<SpatialTreeNode<T>>, double, GlobalLocalSolveResult> solveLocally)
    {
        ArgumentNullException.ThrowIfNull(solveLocally);
        if (trees.Length is < 1 or > 3)
            throw new ArgumentException("A global search requires one to three hierarchies.", nameof(trees));
        ValidateOptions(trees.Length, options);
        var roots = new SpatialTreeNode<T>[trees.Length];
        var anyEmpty = false;
        for (var i = 0; i < roots.Length; i++)
        {
            var tree = trees[i] ?? throw new ArgumentException("Tree entries must be non-null.", nameof(trees));
            if (tree.Root is { } root)
                roots[i] = root;
            else
                anyEmpty = true;
        }

        if (anyEmpty)
            return;
        if (options.Mode == GlobalSearchMode.RayIntersection && !roots[0].IsLeaf)
            throw new ArgumentException("The first tree must be a leaf containing the ray origin.", nameof(trees));

        var bestSquared = options.StartingBound;

        var pending = new Stack<SpatialTreeNode<T>[]>();
        pending.Push(roots);
        while (pending.TryPop(out var branch))
        {
            while (BranchMayContainAnswers(branch, options, bestSquared))
            {
                if (IsReadyForLocalSolve(branch))
                {
                    var result = solveLocally(branch, bestSquared);
                    if (result.BestSquared is { } replacement)
                    {
                        if (!options.IsValidBound(replacement))
                            throw new InvalidOperationException("The local solve returned an invalid objective bound.");
                        bestSquared = replacement;
                    }

                    if (!result.NeedsSubdivision)
                        break;
                }

                var (index, secondChildFirst) = SelectSubdivision(branch, options);
                if ((uint)index >= (uint)branch.Length || branch[index].FirstChild is not { } first)
                    throw new InvalidOperationException("A branch requested subdivision without a valid child pair.");

                var second = branch[index].SecondChild!;
                var deferred = (SpatialTreeNode<T>[])branch.Clone();
                branch[index] = secondChildFirst ? second : first;
                deferred[index] = secondChildFirst ? first : second;
                pending.Push(deferred);
            }
        }
    }

    /// <summary>Identifies a subdivision node backed by a Bézier surface patch.</summary>
    /// <remarks>A patch whose first child is auxiliary data is treated as a leaf by the default traversal.</remarks>
    protected virtual bool IsBezierSurface(SpatialTreeNode<T> node) => false;

    /// <summary>Checks whether the current tuple is eligible for a local solve.</summary>
    protected virtual bool IsReadyForLocalSolve(ReadOnlySpan<SpatialTreeNode<T>> branch)
    {
        foreach (var node in branch)
        {
            if (CanSubdivide(node))
                return false;
        }

        return true;
    }

    /// <summary>Selects a tree to subdivide and whether its second child is visited first.</summary>
    /// <remarks>The widest spatial diagonal wins, with equal diagonals resolved in favor of the later tree.</remarks>
    protected virtual (int Index, bool SecondChildFirst) SelectSubdivision(
        ReadOnlySpan<SpatialTreeNode<T>> branch, GlobalSearchOptions options)
    {
        var index = -1;
        var largest = 0.0;
        for (var i = 0; i < branch.Length; i++)
        {
            var node = branch[i];
            var sizeSquared = node.Bounds.Size.LengthSquared;
            if (!CanSubdivide(node) || sizeSquared < largest)
                continue;
            index = i;
            largest = sizeSquared;
        }

        if (index < 0 || branch.Length == 1)
            return (index, false);

        var first = branch[index].FirstChild!.Bounds.Evaluate(0.5, 0.5, 0.5);
        var second = branch[index].SecondChild!.Bounds.Evaluate(0.5, 0.5, 0.5);
        var other = branch[index == 0 ? 1 : 0].Bounds;
        var center = other.Evaluate(0.5, 0.5, 0.5);
        var orderingOrigin = options.Mode == GlobalSearchMode.RayIntersection ? other.Min : center;
        var orderingLine = new Line3d(orderingOrigin, options.Direction);
        var secondFirst = options.Mode switch
        {
            GlobalSearchMode.RayIntersection or GlobalSearchMode.SignedDirectedMinimize3d =>
                orderingLine.ClosestParameterTo(second) < orderingLine.ClosestParameterTo(first),
            GlobalSearchMode.MinimizeDistance or GlobalSearchMode.ProjectedMinimize or
                GlobalSearchMode.DirectedMinimize or GlobalSearchMode.SignedDirectedMinimize =>
                second.OffsetFrom(center).LengthSquared < first.OffsetFrom(center).LengthSquared,
            GlobalSearchMode.MaximizeDistance or GlobalSearchMode.ProjectedMaximize or GlobalSearchMode.DirectedMaximize =>
                second.OffsetFrom(center).LengthSquared > first.OffsetFrom(center).LengthSquared,
            _ => false,
        };

        return (index, secondFirst);
    }

    private bool CanSubdivide(SpatialTreeNode<T> node) =>
        node.FirstChild is { } first && (!IsBezierSurface(node) || IsBezierSurface(first));

    private static void ValidateOptions(int treeCount, GlobalSearchOptions options)
    {
        var mode = options.Mode;
        if ((treeCount == 3 && mode is not (GlobalSearchMode.Find or GlobalSearchMode.Intersect)) ||
            (treeCount != 2 && mode is (GlobalSearchMode.RayIntersection or GlobalSearchMode.SignedDirectedMinimize3d)))
            throw new ArgumentException("The search mode is unsupported for this tree count.", nameof(options));

        if (!options.HasValidObjectiveSettings)
            throw new ArgumentException("The search mode, spatial tolerance, or objective bound is invalid.", nameof(options));

        if (treeCount > 1)
            ValidatePruningOptions(options);
    }
}
