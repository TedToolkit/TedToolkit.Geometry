// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the projected bounds index in solidcore/src/eval/forms_view_queries.rs.

using System.Diagnostics.CodeAnalysis;
using System.Numerics;

namespace TedToolkit.Geometry;

/// <summary>An index of conservative world-space curve bounds for projected picking.</summary>
public sealed class FormViewportBoundsIndex
{
    /// <summary>The maximum number of source bounds in one index.</summary>
    public const int MaximumCurves = 65_536;

    private readonly Entry[] _entries;
    private readonly Node? _root;

    private FormViewportBoundsIndex(Entry[] entries)
    {
        _entries = entries;
        if (entries.Length > 0)
            _root = Build(entries, 0, entries.Length);
    }

    /// <summary>Creates an index when all bounds are finite and in the supplied order.</summary>
    public static FormViewportBoundsIndex? Create(ReadOnlySpan<Bounds3d> bounds)
    {
        if (bounds.Length > MaximumCurves)
            return null;
        var entries = new Entry[bounds.Length];
        for (var i = 0; i < bounds.Length; i++)
        {
            if (!bounds[i].IsValid || !bounds[i].Min.IsFinite || !bounds[i].Max.IsFinite)
                return null;
            entries[i] = new(i, bounds[i]);
        }
        return new(entries);
    }

    /// <summary>Collects every candidate within the budget. Exceeding the budget refuses the whole query.</summary>
    public bool TryGetCandidates(FormViewportProjection projection, Vector2 pixel, float radius, int limit,
        [NotNullWhen(true)] out IReadOnlyList<int>? candidates)
    {
        candidates = null;
        if (limit < 0)
            return false;
        var collected = new List<int>();
        if (_root is not null && !Collect(_root, projection, pixel, radius, limit, collected))
            return false;
        candidates = collected;
        return true;
    }

    private bool Collect(Node node, FormViewportProjection projection, Vector2 pixel, float radius, int limit, List<int> output)
    {
        if (!projection.IsNear(node.Bounds, pixel, radius))
            return true;
        if (node.Left is { } left && node.Right is { } right)
            return Collect(left, projection, pixel, radius, limit, output) &&
                   Collect(right, projection, pixel, radius, limit, output);

        foreach (var entry in _entries.AsSpan(node.Start, node.Count))
        {
            if (!projection.IsNear(entry.Bounds, pixel, radius))
                continue;
            if (output.Count == limit)
                return false;
            output.Add(entry.Index);
        }
        return true;
    }

    private static Node Build(Entry[] entries, int start, int count)
    {
        var bounds = entries[start].Bounds;
        foreach (var entry in entries.AsSpan(start + 1, count - 1))
            bounds = bounds.Union(entry.Bounds);
        if (count <= 8)
            return new(bounds, start, count, null, null);

        var size = bounds.Size;
        var axis = CompareCoordinate(size.X, size.Y) >= 0 && CompareCoordinate(size.X, size.Z) >= 0
            ? 0 : CompareCoordinate(size.Y, size.Z) >= 0 ? 1 : 2;
        entries.AsSpan(start, count).Sort((first, second) =>
        {
            var order = CompareCoordinate(Center(first.Bounds, axis), Center(second.Bounds, axis));
            return order != 0 ? order : first.Index.CompareTo(second.Index);
        });
        var middle = count / 2;
        return new(bounds, start, count, Build(entries, start, middle), Build(entries, start + middle, count - middle));
    }

    private static double Center(Bounds3d bounds, int axis)
    {
        var interval = bounds.GetAxis(axis);
        return interval.Min * .5 + interval.Max * .5;
    }

    private static int CompareCoordinate(double first, double second) =>
        first == 0 && second == 0
            ? BitConverter.DoubleToInt64Bits(first).CompareTo(BitConverter.DoubleToInt64Bits(second))
            : first.CompareTo(second);

    private readonly record struct Entry(int Index, Bounds3d Bounds);

    private sealed record Node(Bounds3d Bounds, int Start, int Count, Node? Left, Node? Right);
}
