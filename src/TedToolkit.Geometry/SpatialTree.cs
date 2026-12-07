// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmTree in SmTree.h and SmTree.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents an ordered spatial hierarchy or a mutable index of bounded items.</summary>
/// <typeparam name="T">The reference type of spatial items and optional subdivision data.</typeparam>
/// <remarks>Finish mutations before enumerating entries or leaves. Expanding an item index replaces its nodes.</remarks>
public sealed partial class SpatialTree<T> where T : class
{
    internal const double ContainmentTolerance = 1e-12;
    private readonly List<SpatialTreeNode<T>> _nodes = [];
    private readonly bool _index;

    /// <summary>Creates a spatial index with the supplied initial root bounds.</summary>
    /// <param name="bounds">The initial spatial extent that should contain the indexed items.</param>
    /// <exception cref="ArgumentException">The bounds are invalid or nonfinite.</exception>
    public SpatialTree(Bounds3d bounds) : this(new SpatialTreeNode<T>(bounds), index: true)
    {
    }

    private SpatialTree(SpatialTreeNode<T>? root, bool index)
    {
        _index = index;
        Root = root;
        Nodes = _nodes.AsReadOnly();
        if (root is null)
            return;

        Register(root);
        foreach (var node in root.EnumerateDescendants())
            Register(node);
    }

    /// <summary>Gets the current root, or null for an empty subdivision hierarchy.</summary>
    public SpatialTreeNode<T>? Root { get; private set; }

    /// <summary>Gets the current nodes in registration order.</summary>
    public IReadOnlyList<SpatialTreeNode<T>> Nodes { get; }

    /// <summary>Gets or sets the optional object owning the hierarchy.</summary>
    public object? Owner { get; set; }

    /// <summary>Adopts a detached subdivision hierarchy.</summary>
    /// <param name="root">The detached root, or null for an empty hierarchy.</param>
    /// <returns>The tree containing the supplied nodes.</returns>
    /// <exception cref="ArgumentException">The node already has a parent or belongs to a tree.</exception>
    public static SpatialTree<T> FromHierarchy(SpatialTreeNode<T>? root)
    {
        if (root is not null && (root.Parent is not null || root.Tree is not null))
            throw new ArgumentException("The hierarchy root must be detached.", nameof(root));
        return new(root, index: false);
    }

    /// <summary>Creates a one-node hierarchy centered on the supplied point.</summary>
    /// <param name="point">The center of the node.</param>
    /// <param name="halfSize">The nonnegative expansion in each direction.</param>
    /// <param name="includePointEntry">Whether to store a point-sized entry without an item.</param>
    /// <returns>The single-point hierarchy.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The half size is negative or nonfinite.</exception>
    public static SpatialTree<T> FromPoint(Point3d point, double halfSize, bool includePointEntry = false)
    {
        if (halfSize < 0.0 || !double.IsFinite(halfSize))
            throw new ArgumentOutOfRangeException(nameof(halfSize));
        var pointBounds = new Bounds3d(point);
        var root = new SpatialTreeNode<T>(pointBounds.Expand(halfSize));
        if (includePointEntry)
            root.AddEntry(new(null, pointBounds));
        return new(root, index: false);
    }

    /// <summary>Finds the deepest preferred node containing the query bounds.</summary>
    /// <param name="bounds">The valid bounds to locate.</param>
    /// <returns>The containing node, or null if the bounds lie outside the root. The first child wins ties.</returns>
    public SpatialTreeNode<T>? FindContainingNode(Bounds3d bounds)
    {
        var node = Root;
        if (node is null || !bounds.IsValid || !bounds.IsContainedBy(node.Bounds, ContainmentTolerance))
            return null;

        while (node.FirstChild is { } first)
        {
            var second = node.SecondChild!;
            if (bounds.IsContainedBy(first.Bounds, ContainmentTolerance))
                node = first;
            else if (bounds.IsContainedBy(second.Bounds, ContainmentTolerance))
                node = second;
            else
                break;
        }
        return node;
    }

    /// <summary>Gets the first leaf in first-child order, or null for an empty hierarchy.</summary>
    public SpatialTreeNode<T>? FirstLeaf => Root is { } root ? FirstLeafOf(root) : null;

    /// <summary>Gets the next leaf in first-child order.</summary>
    /// <param name="current">The current leaf in this tree.</param>
    /// <returns>The next leaf, or null when traversal is exhausted.</returns>
    /// <exception cref="ArgumentNullException">The current node is null.</exception>
    /// <exception cref="ArgumentException">The node belongs to another tree, is detached, or has children.</exception>
    public SpatialTreeNode<T>? GetNextLeaf(SpatialTreeNode<T> current)
    {
        ArgumentNullException.ThrowIfNull(current);
        if (!ReferenceEquals(current.Tree, this) || !current.IsLeaf)
            throw new ArgumentException("The current node must be a leaf of this tree.", nameof(current));

        var node = current;
        while (node.Parent is { } parent)
        {
            if (ReferenceEquals(node, parent.FirstChild))
                return FirstLeafOf(parent.SecondChild!);
            node = parent;
        }
        return null;
    }

    /// <summary>Enumerates leaves in first-child order.</summary>
    /// <returns>The current leaves.</returns>
    public IEnumerable<SpatialTreeNode<T>> EnumerateLeaves()
    {
        for (var node = FirstLeaf; node is not null; node = GetNextLeaf(node))
            yield return node;
    }

    /// <summary>Tests whether any leaf bounds intersect the supplied box, including touching.</summary>
    /// <param name="bounds">The search box.</param>
    /// <returns>Whether the box intersects a leaf's spatial bounds.</returns>
    public bool Intersects(Bounds3d bounds)
    {
        foreach (var node in IntersectingNodes(bounds))
        {
            if (node.IsLeaf)
                return true;
        }
        return false;
    }

    /// <summary>Enumerates indexed entries that intersect the supplied box, including touching.</summary>
    /// <param name="bounds">The search box.</param>
    /// <returns>Entries at each visited node, with the second subtree visited before the first.</returns>
    public IEnumerable<SpatialTreeEntry<T>> Query(Bounds3d bounds)
    {
        foreach (var node in IntersectingNodes(bounds))
        foreach (var entry in node.EnumerateEntries())
        {
            if (!entry.Bounds.IsDisjointFrom(bounds))
                yield return entry;
        }
    }

    /// <summary>Enumerates every indexed entry in node registration order and node-local list order.</summary>
    /// <returns>The current entries.</returns>
    public IEnumerable<SpatialTreeEntry<T>> EnumerateEntries()
    {
        foreach (var node in _nodes)
        foreach (var entry in node.EnumerateEntries())
            yield return entry;
    }

    private IEnumerable<SpatialTreeNode<T>> IntersectingNodes(Bounds3d bounds)
    {
        if (Root is null || !bounds.IsValid)
            yield break;

        var pending = new Stack<SpatialTreeNode<T>>();
        pending.Push(Root);
        while (pending.TryPop(out var node))
        {
            if (node.Bounds.IsDisjointFrom(bounds))
                continue;
            yield return node;
            if (node.FirstChild is not null)
            {
                pending.Push(node.FirstChild);
                pending.Push(node.SecondChild!);
            }
        }
    }

    private void Register(SpatialTreeNode<T> node)
    {
        node.Tree = this;
        _nodes.Add(node);
    }

    private static SpatialTreeNode<T> FirstLeafOf(SpatialTreeNode<T> node)
    {
        while (node.FirstChild is { } first)
            node = first;
        return node;
    }

    internal static void ValidateBounds(Bounds3d bounds, string parameterName)
    {
        if (!bounds.IsValid || !double.IsFinite(bounds.MaximumMagnitude) || !double.IsFinite(bounds.MaximumLength))
            throw new ArgumentException("Spatial bounds must have finite, ordered endpoints and finite lengths.", parameterName);
    }
}
