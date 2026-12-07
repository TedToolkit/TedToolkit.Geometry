// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SpatialIndex in topology/brep/validation/spatial.rs.

namespace TedToolkit.Geometry;

internal sealed class ValidationSpatialIndex
{
    private const int LeafCapacity = 8;
    private readonly Entry[] _entries;
    private readonly int[] _withoutBounds;
    private readonly List<Node> _nodes = [];
    private readonly int _count;

    internal ValidationSpatialIndex(ReadOnlySpan<Bounds3d?> boxes, CancellationToken cancellationToken = default)
    {
        var bounded = new List<Entry>();
        var unbounded = new List<int>();
        _count = boxes.Length;
        for (var i = 0; i < boxes.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (boxes[i] is { } box && IsFinite(box))
                bounded.Add(new(i, box));
            else
                unbounded.Add(i);
        }
        _entries = bounded.ToArray();
        _withoutBounds = unbounded.ToArray();
        if (_entries.Length == 0)
            return;

        _nodes.Add(CreateNode(0, _entries.Length));
        var pending = new Stack<(int Index, int Axis)>();
        pending.Push((0, 0));
        while (pending.TryPop(out var item))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var node = _nodes[item.Index];
            if (node.Count <= LeafCapacity)
                continue;

            Array.Sort(_entries, node.Start, node.Count, EntryComparer.ForAxis(item.Axis));
            var leftCount = node.Count / 2;
            var left = _nodes.Count;
            _nodes.Add(CreateNode(node.Start, leftCount));
            _nodes.Add(CreateNode(node.Start + leftCount, node.Count - leftCount));
            _nodes[item.Index] = node with { LeftChild = left };
            var nextAxis = (item.Axis + 1) % 3;
            pending.Push((left + 1, nextAxis));
            pending.Push((left, nextAxis));
        }
    }

    internal int[] NearPoint(Point3d point, double tolerance) => point.IsFinite && IsTolerance(tolerance)
        ? Select(box => box.GetAxis(0).DistanceTo(point.X) <= tolerance &&
                        box.GetAxis(1).DistanceTo(point.Y) <= tolerance && box.GetAxis(2).DistanceTo(point.Z) <= tolerance)
        : AllCandidates();

    internal int[] Overlapping(Bounds3d box, double tolerance) => IsFinite(box) && IsTolerance(tolerance)
        ? Select(candidate => !box.IsDisjointFrom(candidate, tolerance)) : AllCandidates();

    internal int[] AllCandidates() => Enumerable.Range(0, _count).ToArray();

    private int[] Select(Func<Bounds3d, bool> keep)
    {
        var result = new List<int>(_withoutBounds);
        var pending = new Stack<int>();
        if (_nodes.Count > 0)
            pending.Push(0);
        while (pending.TryPop(out var current))
        {
            var node = _nodes[current];
            if (!keep(node.Bounds))
                continue;
            if (node.LeftChild >= 0)
            {
                pending.Push(node.LeftChild + 1);
                pending.Push(node.LeftChild);
                continue;
            }
            foreach (var entry in _entries.AsSpan(node.Start, node.Count))
                if (keep(entry.Bounds))
                    result.Add(entry.Ordinal);
        }
        result.Sort();
        return result.ToArray();
    }

    private Node CreateNode(int start, int count)
    {
        var box = _entries[start].Bounds;
        foreach (var entry in _entries.AsSpan(start + 1, count - 1))
            box = box.Union(entry.Bounds);
        return new(box, start, count, -1);
    }

    private static bool IsFinite(Bounds3d box) => box.IsValid && box.Min.IsFinite && box.Max.IsFinite;

    private static bool IsTolerance(double tolerance) => tolerance >= 0 && double.IsFinite(tolerance);

    private readonly record struct Entry(int Ordinal, Bounds3d Bounds);
    private readonly record struct Node(Bounds3d Bounds, int Start, int Count, int LeftChild);

    private sealed class EntryComparer(int axis) : IComparer<Entry>
    {
        private static readonly EntryComparer[] Comparers = [new(0), new(1), new(2)];

        internal static EntryComparer ForAxis(int axis) => Comparers[axis];

        public int Compare(Entry a, Entry b)
        {
            var order = a.Bounds.GetAxis(axis).Min.CompareTo(b.Bounds.GetAxis(axis).Min);
            return order != 0 ? order : a.Ordinal.CompareTo(b.Ordinal);
        }
    }
}
