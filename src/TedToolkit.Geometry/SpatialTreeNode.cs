// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmTreeNode and SmObjectList, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Identifies the geometry represented by a spatial node.</summary>
public enum SpatialNodeGeometry
{
    /// <summary>No geometry type has been assigned.</summary>
    None,

    /// <summary>The node represents general geometry.</summary>
    General,

    /// <summary>The node represents line segments.</summary>
    LineSegment,

    /// <summary>The node represents polygons.</summary>
    Polygon,
}

/// <summary>Represents an item and its indexed bounds.</summary>
/// <typeparam name="T">The reference type of the spatial item.</typeparam>
/// <param name="Item">The item or null for the optional single-point entry.</param>
/// <param name="Bounds">The bounds used to index the item.</param>
public readonly record struct SpatialTreeEntry<T>(T? Item, Bounds3d Bounds) where T : class;

/// <summary>Represents a node in an ordered binary spatial hierarchy.</summary>
/// <typeparam name="T">The reference type of spatial items and optional node data.</typeparam>
public sealed class SpatialTreeNode<T> where T : class
{
    private List<SpatialTreeEntry<T>>? _entries;

    /// <summary>Creates a detached leaf with the supplied geometric bounds.</summary>
    /// <param name="bounds">The finite spatial bounds of the leaf.</param>
    /// <param name="data">Optional data carried by a subdivision node.</param>
    /// <param name="geometry">The geometry type assigned to the node.</param>
    public SpatialTreeNode(Bounds3d bounds, T? data = null, SpatialNodeGeometry geometry = SpatialNodeGeometry.None)
    {
        SpatialTree<T>.ValidateBounds(bounds, nameof(bounds));
        Bounds = bounds;
        Data = data;
        Geometry = geometry;
    }

    /// <summary>Gets the bounds enclosing this node and its children.</summary>
    public Bounds3d Bounds { get; }

    /// <summary>Gets the optional subdivision data.</summary>
    public T? Data { get; }

    /// <summary>Gets the geometry type assigned to the node.</summary>
    public SpatialNodeGeometry Geometry { get; }

    /// <summary>Gets the parent, or null at the root.</summary>
    public SpatialTreeNode<T>? Parent { get; private set; }

    /// <summary>Gets the first child, or null for a leaf.</summary>
    public SpatialTreeNode<T>? FirstChild { get; private set; }

    /// <summary>Gets the second child, or null for a leaf.</summary>
    public SpatialTreeNode<T>? SecondChild { get; private set; }

    /// <summary>Gets the containing tree, or null while the node is detached.</summary>
    public SpatialTree<T>? Tree { get; internal set; }

    /// <summary>Gets whether the node has no children.</summary>
    public bool IsLeaf => FirstChild is null;

    /// <summary>Creates a parent for two detached subtrees in the supplied order.</summary>
    /// <param name="first">The first subtree.</param>
    /// <param name="second">The second subtree.</param>
    /// <param name="bounds">Optional enclosing bounds. The default is the union of the child bounds.</param>
    /// <param name="data">Optional data carried by the parent.</param>
    /// <param name="geometry">The geometry type assigned to the parent.</param>
    /// <returns>The new parent of both subtrees.</returns>
    /// <exception cref="ArgumentNullException">Either child is null.</exception>
    /// <exception cref="ArgumentException">The children coincide, belong to another hierarchy, or extend beyond the parent bounds.</exception>
    public static SpatialTreeNode<T> Join(SpatialTreeNode<T> first, SpatialTreeNode<T> second, Bounds3d? bounds = null,
        T? data = null, SpatialNodeGeometry geometry = SpatialNodeGeometry.None)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (ReferenceEquals(first, second) || first.Parent is not null || second.Parent is not null
            || first.Tree is not null || second.Tree is not null)
            throw new ArgumentException("The children must be distinct detached subtrees.");

        var enclosure = bounds ?? first.Bounds.Union(second.Bounds);
        if (!first.Bounds.IsContainedBy(enclosure, SpatialTree<T>.ContainmentTolerance)
            || !second.Bounds.IsContainedBy(enclosure, SpatialTree<T>.ContainmentTolerance))
            throw new ArgumentException("The parent bounds must enclose both children.", nameof(bounds));

        var parent = new SpatialTreeNode<T>(enclosure, data, geometry);
        parent.Attach(first, second);
        return parent;
    }

    /// <summary>Tests whether the given node is this node or one of its ancestors.</summary>
    /// <param name="ancestor">The proposed ancestor. Null returns false.</param>
    /// <returns>Whether the node belongs to the ancestor's subtree.</returns>
    public bool IsDescendantOf(SpatialTreeNode<T>? ancestor)
    {
        for (var node = this; node is not null; node = node.Parent)
        {
            if (ReferenceEquals(node, ancestor))
                return true;
        }
        return false;
    }

    /// <summary>Enumerates descendants in breadth-first order, visiting the first child before the second.</summary>
    /// <returns>The descendants, excluding this node.</returns>
    public IEnumerable<SpatialTreeNode<T>> EnumerateDescendants()
    {
        if (FirstChild is null)
            yield break;

        var pending = new Queue<SpatialTreeNode<T>>();
        pending.Enqueue(FirstChild);
        pending.Enqueue(SecondChild!);
        while (pending.TryDequeue(out var node))
        {
            yield return node;
            if (node.FirstChild is not null)
            {
                pending.Enqueue(node.FirstChild);
                pending.Enqueue(node.SecondChild!);
            }
        }
    }

    /// <summary>Enumerates the entries stored directly at this node in head-to-tail order.</summary>
    /// <returns>The node entries, including a point marker if present.</returns>
    public IEnumerable<SpatialTreeEntry<T>> EnumerateEntries()
    {
        var entries = _entries;
        if (entries is null)
            yield break;
        for (var i = entries.Count - 1; i >= 0; i--)
            yield return entries[i];
    }

    internal int EntryCount => _entries?.Count ?? 0;

    internal void Attach(SpatialTreeNode<T> first, SpatialTreeNode<T> second)
    {
        FirstChild = first;
        SecondChild = second;
        first.Parent = second.Parent = this;
    }

    internal void AddEntry(SpatialTreeEntry<T> entry) => (_entries ??= []).Add(entry);

    internal List<SpatialTreeEntry<T>>? DetachEntries()
    {
        var previous = _entries;
        _entries = null;
        return previous;
    }

    internal bool TryExtendEntry(SpatialTreeEntry<T> entry)
    {
        var index = IndexOf(entry.Item);
        if (index < 0)
            return false;

        var previous = _entries![index];
        _entries[index] = previous with { Bounds = previous.Bounds.Union(entry.Bounds) };
        return true;
    }

    internal bool RemoveEntry(T? item)
    {
        var index = IndexOf(item);
        if (index < 0)
            return false;
        _entries!.RemoveAt(index);
        return true;
    }

    private int IndexOf(T? item)
    {
        if (_entries is null)
            return -1;

        for (var i = _entries.Count - 1; i >= 0; i--)
        {
            if (ReferenceEquals(_entries[i].Item, item))
                return i;
        }
        return -1;
    }
}
