// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmTree::AddToSpatialTree and RmFromSpatialTree, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class SpatialTree<T> where T : class
{
    private int _maximumEntries = 10;
    private double _minimumSizeRatio = 100.0;
    private double _reduction = 0.4545;

    /// <summary>Gets or sets the entry count at which an eligible leaf is split.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The value is less than one.</exception>
    public int MaximumEntriesPerNode
    {
        get => _maximumEntries;
        set
        {
            ArgumentOutOfRangeException.ThrowIfLessThan(value, 1);
            _maximumEntries = value;
        }
    }

    /// <summary>Gets or sets the largest allowed ratio of root diagonal to a splittable node's diagonal.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The value is not positive and finite.</exception>
    public double MinimumSizeRatio
    {
        get => _minimumSizeRatio;
        set
        {
            if (!(value > 0.0) || !double.IsFinite(value))
                throw new ArgumentOutOfRangeException(nameof(value));
            _minimumSizeRatio = value;
        }
    }

    /// <summary>Gets or sets the fraction cut from each end of the longest axis to form two child boxes.</summary>
    /// <remarks>A value less than one half makes the child boxes overlap.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The value is outside the finite range from zero to one.</exception>
    public double NodeReduction
    {
        get => _reduction;
        set
        {
            if (!(value >= 0.0 && value <= 1.0))
                throw new ArgumentOutOfRangeException(nameof(value));
            _reduction = value;
        }
    }

    /// <summary>Inserts an item into the smallest preferred containing node.</summary>
    /// <param name="bounds">The item's finite spatial bounds.</param>
    /// <param name="item">The object to index by reference identity.</param>
    /// <param name="geometry">The geometry type used for any new split nodes.</param>
    /// <remarks>An existing item in the selected node has its bounds extended. Other nodes may also contain the item.</remarks>
    /// <exception cref="ArgumentNullException">The item is null.</exception>
    /// <exception cref="ArgumentException">The bounds cannot be represented as a finite, ordered extent.</exception>
    /// <exception cref="InvalidOperationException">The tree was created as a subdivision hierarchy.</exception>
    public void Add(Bounds3d bounds, T item, SpatialNodeGeometry geometry = SpatialNodeGeometry.General)
    {
        ArgumentNullException.ThrowIfNull(item);
        EnsureContains(bounds, geometry);
        AddContained(new(item, bounds), geometry);
    }

    /// <summary>Rebuilds the item index with sufficient root bounds when the supplied extent lies outside it.</summary>
    /// <param name="bounds">The finite extent to include.</param>
    /// <param name="geometry">The geometry type used for the rebuilt root and its split nodes.</param>
    /// <remarks>The new root encloses the supplied extent and existing entry bounds with the native margins.</remarks>
    /// <exception cref="ArgumentException">The bounds cannot be represented as a finite, ordered extent.</exception>
    /// <exception cref="InvalidOperationException">The tree was created as a subdivision hierarchy.</exception>
    public void EnsureContains(Bounds3d bounds, SpatialNodeGeometry geometry = SpatialNodeGeometry.General)
    {
        if (!_index)
            throw new InvalidOperationException("The tree must be a mutable item index.");
        ValidateBounds(bounds, nameof(bounds));
        if (bounds.IsContainedBy(Root!.Bounds, ContainmentTolerance))
            return;

        var entries = EnumerateEntries().ToArray();
        var enclosure = bounds;
        foreach (var entry in entries)
            enclosure = enclosure.Union(entry.Bounds);

        var size = enclosure.Size;
        enclosure = enclosure.Expand(1e-24 * enclosure.MaximumLength);
        enclosure = enclosure.Include(enclosure.Max.Along(size, 0.15));
        enclosure = enclosure.Include(enclosure.Min.Along(size, -0.15));
        ValidateBounds(enclosure, nameof(bounds));

        var root = new SpatialTreeNode<T>(enclosure, geometry: geometry);
        foreach (var node in _nodes)
            node.Tree = null;
        _nodes.Clear();
        Root = root;
        Register(root);
        foreach (var entry in entries)
            AddContained(entry, geometry);
    }

    /// <summary>Removes the first matching item from the preferred containing node or its ancestors.</summary>
    /// <param name="bounds">The bounds used to locate the item.</param>
    /// <param name="item">The item to compare by identity, or null for a single-point entry.</param>
    /// <returns>Whether the item was found and removed.</returns>
    /// <remarks>Removal preserves the existing node bounds and relationships.</remarks>
    public bool Remove(Bounds3d bounds, T? item)
    {
        for (var node = FindContainingNode(bounds); node is not null; node = node.Parent)
        {
            if (node.RemoveEntry(item))
                return true;
        }
        return false;
    }

    private void AddContained(SpatialTreeEntry<T> entry, SpatialNodeGeometry geometry)
    {
        var node = FindContainingNode(entry.Bounds)!;
        if (node.TryExtendEntry(entry))
            return;

        node.AddEntry(entry);
        if (!node.IsLeaf || node.EntryCount < _maximumEntries
            || Math.Sqrt(Root!.Bounds.Size.LengthSquared) > Math.Sqrt(node.Bounds.Size.LengthSquared) * _minimumSizeRatio)
            return;

        SplitLeaf(node, geometry);
    }

    private void SplitLeaf(SpatialTreeNode<T> node, SpatialNodeGeometry geometry)
    {
        var parentBounds = node.Bounds;
        var size = parentBounds.Size;
        var axis = size.X >= size.Y && size.X >= size.Z ? 0
            : size.Y >= size.Z ? 1 : 2;
        var interval = parentBounds.GetAxis(axis);
        var reduction = interval.Length * _reduction;
        parentBounds.TryWithMaximum(axis, interval.Max - reduction, out var firstBounds);
        parentBounds.TryWithMinimum(axis, interval.Min + reduction, out var secondBounds);
        var first = new SpatialTreeNode<T>(firstBounds, geometry: geometry);
        var second = new SpatialTreeNode<T>(secondBounds, geometry: geometry);
        node.Attach(first, second);
        Register(first);
        Register(second);

        var entries = node.DetachEntries()!;
        for (var i = entries.Count - 1; i >= 0; i--)
        {
            var entry = entries[i];
            FindContainingNode(entry.Bounds)!.AddEntry(entry);
        }
    }
}
