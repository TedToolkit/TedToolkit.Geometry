// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmTreeNode surface traversal and propagation, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Provides adjacency and trim-state operations for an ordered surface subdivision.</summary>
public static class SurfaceSubdivision
{
    /// <summary>Enumerates the leaf neighbors on one UV side in native child order.</summary>
    /// <typeparam name="T">The data carried by each subdivision node.</typeparam>
    /// <param name="node">The node whose side is queried.</param>
    /// <param name="side">The side in the U or V direction.</param>
    /// <returns>Adjacent leaves reached by matching the tangential split path.</returns>
    /// <exception cref="ArgumentNullException">The node is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The side is undefined.</exception>
    public static IEnumerable<SpatialTreeNode<T>> EnumerateNeighbors<T>(
        this SpatialTreeNode<T> node, SurfaceSubdivisionSide side) where T : SurfaceSubdivisionData
    {
        ArgumentNullException.ThrowIfNull(node);
        if (side is < SurfaceSubdivisionSide.Left or > SurfaceSubdivisionSide.Top)
            throw new ArgumentOutOfRangeException(nameof(side));

        var axis = side is SurfaceSubdivisionSide.Left or SurfaceSubdivisionSide.Right ? SurfaceSplitAxis.U : SurfaceSplitAxis.V;
        var searchFirst = side is SurfaceSubdivisionSide.Left or SurfaceSubdivisionSide.Bottom;
        return FindNeighbors(node, axis, searchFirst);
    }

    /// <summary>Enumerates leaf neighbors in left, right, bottom, and top order.</summary>
    /// <typeparam name="T">The data carried by each subdivision node.</typeparam>
    /// <param name="node">The node whose sides are queried.</param>
    /// <returns>The results for all four sides in order.</returns>
    /// <exception cref="ArgumentNullException">The node is null.</exception>
    public static IEnumerable<SpatialTreeNode<T>> EnumerateNeighbors<T>(this SpatialTreeNode<T> node) where T : SurfaceSubdivisionData
    {
        ArgumentNullException.ThrowIfNull(node);
        foreach (var neighbor in FindNeighbors(node, SurfaceSplitAxis.U, searchFirst: true))
            yield return neighbor;
        foreach (var neighbor in FindNeighbors(node, SurfaceSplitAxis.U, searchFirst: false))
            yield return neighbor;
        foreach (var neighbor in FindNeighbors(node, SurfaceSplitAxis.V, searchFirst: true))
            yield return neighbor;
        foreach (var neighbor in FindNeighbors(node, SurfaceSplitAxis.V, searchFirst: false))
            yield return neighbor;
    }

    /// <summary>Enumerates the root and its breadth-first descendants.</summary>
    /// <typeparam name="T">The data carried by each subdivision node.</typeparam>
    /// <param name="node">A member of the surface subdivision.</param>
    /// <returns>The family rooted at the node's highest ancestor, or an empty sequence for a node without surface data.</returns>
    /// <exception cref="ArgumentNullException">The node is null.</exception>
    public static IEnumerable<SpatialTreeNode<T>> EnumerateFamily<T>(this SpatialTreeNode<T> node) where T : SurfaceSubdivisionData
    {
        ArgumentNullException.ThrowIfNull(node);
        if (node.Data is null)
            yield break;

        while (node.Parent is { } parent)
            node = parent;
        yield return node;
        foreach (var descendant in node.EnumerateDescendants())
            yield return descendant;
    }

    /// <summary>Takes one child step toward the upper-left corner of the node.</summary>
    /// <typeparam name="T">The data carried by each subdivision node.</typeparam>
    /// <param name="node">The current node.</param>
    /// <returns>The node itself if it is a leaf, the first child on a U split, or the second child on a V split.</returns>
    /// <remarks>A branch with missing surface data selects its first child. A branch with an unspecified split selects its second child.</remarks>
    /// <exception cref="ArgumentNullException">The node is null.</exception>
    public static SpatialTreeNode<T> GetUpperLeftChildOrSelf<T>(this SpatialTreeNode<T> node) where T : SurfaceSubdivisionData
    {
        ArgumentNullException.ThrowIfNull(node);
        if (node.FirstChild is not { } first)
            return node;

        return node.Data is null || node.Data.SplitAxis == SurfaceSplitAxis.U ? first : node.SecondChild!;
    }

    /// <summary>Propagates a changed mark or classification toward the root using the native transitions.</summary>
    /// <typeparam name="T">The data carried by each subdivision node.</typeparam>
    /// <param name="node">The surface node whose state changed.</param>
    /// <remarks>
    /// A mark rises when both children are marked. Classification rises for a boundary child, two
    /// inside children, or an outside child with an inside sibling. Propagation stops at the first
    /// unchanged parent. Transitioning to inside copies the changed child's face.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The node is null.</exception>
    public static void PropagateToParents<T>(this SpatialTreeNode<T> node) where T : SurfaceSubdivisionData
    {
        ArgumentNullException.ThrowIfNull(node);
        while (node.Data is { } childData && node.Parent is { Data: { } parentData } parent)
        {
            var sibling = ReferenceEquals(parent.FirstChild, node) ? parent.SecondChild : parent.FirstChild;
            if (sibling?.Data is not { } siblingData)
                break;

            var changed = false;
            if (!parentData.IsMarked && childData.IsMarked && siblingData.IsMarked)
            {
                parentData.IsMarked = true;
                changed = true;
            }

            var classification = parentData.Classification;
            if (childData.Classification == SurfaceNodeClassification.Boundary)
                classification = SurfaceNodeClassification.Boundary;
            else if (siblingData.Classification == SurfaceNodeClassification.Inside)
            {
                if (childData.Classification == SurfaceNodeClassification.Inside)
                    classification = SurfaceNodeClassification.Inside;
                else if (childData.Classification == SurfaceNodeClassification.Outside)
                    classification = SurfaceNodeClassification.Outside;
            }

            if (classification != parentData.Classification)
            {
                parentData.Classification = classification;
                if (classification == SurfaceNodeClassification.Inside)
                    parentData.Face = childData.Face;
                changed = true;
            }
            if (!changed)
                break;
            node = parent;
        }
    }

    /// <summary>Copies this node's mark to all of its surface descendants.</summary>
    /// <typeparam name="T">The data carried by each subdivision node.</typeparam>
    /// <param name="node">The source node.</param>
    /// <exception cref="ArgumentNullException">The node is null.</exception>
    public static void PropagateMarkToDescendants<T>(this SpatialTreeNode<T> node) where T : SurfaceSubdivisionData
    {
        ArgumentNullException.ThrowIfNull(node);
        if (node.Data is not { } data)
            return;
        var marked = data.IsMarked;
        foreach (var descendant in node.EnumerateDescendants())
        {
            if (descendant.Data is { } childData)
                childData.IsMarked = marked;
        }
    }

    /// <summary>Clears the traversal marks of the surface root and all of its descendants.</summary>
    /// <typeparam name="T">The data carried by each subdivision node.</typeparam>
    /// <param name="tree">The surface subdivision tree.</param>
    /// <exception cref="ArgumentNullException">The tree is null.</exception>
    public static void ClearMarks<T>(this SpatialTree<T> tree) where T : SurfaceSubdivisionData
    {
        ArgumentNullException.ThrowIfNull(tree);
        if (tree.Root is { Data: { } data } root)
        {
            data.IsMarked = false;
            root.PropagateMarkToDescendants();
        }
    }

    private static IEnumerable<SpatialTreeNode<T>> FindNeighbors<T>(
        SpatialTreeNode<T> node, SurfaceSplitAxis normal, bool searchFirst) where T : SurfaceSubdivisionData
    {
        if (node.Data is null)
            yield break;
        var path = new List<bool>();
        for (var child = node; child.Parent is { Data: { } parentData } parent; child = parent)
        {
            var split = parentData.SplitAxis;
            if (split == SurfaceSplitAxis.None)
                yield break;

            var first = ReferenceEquals(parent.FirstChild, child);
            if (split != normal)
            {
                path.Add(!first);
                continue;
            }
            if (first == searchFirst)
                continue;

            var sibling = searchFirst ? parent.FirstChild! : parent.SecondChild!;
            foreach (var neighbor in VisitSide(sibling, normal, searchFirst, path))
                yield return neighbor;
            yield break;
        }
    }

    private static IEnumerable<SpatialTreeNode<T>> VisitSide<T>(SpatialTreeNode<T> sibling, SurfaceSplitAxis normal,
        bool towardSecond, List<bool> path) where T : SurfaceSubdivisionData
    {
        var pending = new Stack<(SpatialTreeNode<T> Node, int NextBit)>();
        pending.Push((sibling, path.Count - 1));
        while (pending.TryPop(out var position))
        {
            var (node, nextBit) = position;
            if (node.Data is not { } data)
                continue;
            if (node.FirstChild is not { } first)
            {
                yield return node;
                continue;
            }
            if (data.SplitAxis == SurfaceSplitAxis.None)
                continue;

            var second = node.SecondChild!;
            if (data.SplitAxis == normal)
                pending.Push((towardSecond ? second : first, nextBit));
            else if (nextBit >= 0)
                pending.Push((path[nextBit] ? second : first, nextBit - 1));
            else
            {
                pending.Push((second, nextBit));
                pending.Push((first, nextBit));
            }
        }
    }
}
