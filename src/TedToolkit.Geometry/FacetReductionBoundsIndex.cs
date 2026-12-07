// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the stable-face refittable tree in SolidCore's mesh_reduce/collision.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal sealed class FacetReductionBoundsIndex
{
    private readonly int _firstLeaf;
    private readonly int[] _facesBySlot;
    private readonly int[] _leavesByFace;
    private readonly Bounds3d[] _nodes;

    internal FacetReductionBoundsIndex(ReadOnlySpan<Bounds3d> faceBounds, CancellationToken cancellationToken)
    {
        _firstLeaf = 1;
        while (_firstLeaf < faceBounds.Length)
            _firstLeaf = checked(_firstLeaf * 2);
        _facesBySlot = new int[faceBounds.Length];
        _leavesByFace = new int[faceBounds.Length];
        _nodes = new Bounds3d[checked(2 * _firstLeaf)];
        var bounds = faceBounds.ToArray();
        for (var i = 0; i < bounds.Length; i++)
        {
            CheckStride(i, cancellationToken);
            _facesBySlot[i] = i;
        }
        Arrange(_facesBySlot, bounds, cancellationToken);
        for (var i = 0; i < bounds.Length; i++)
        {
            CheckStride(i, cancellationToken);
            var id = _facesBySlot[i];
            var leaf = _firstLeaf + i;
            _nodes[leaf] = bounds[id];
            _leavesByFace[id] = leaf;
        }
        for (var node = _firstLeaf - 1; node >= 1; node--)
        {
            CheckStride(node, cancellationToken);
            _nodes[node] = _nodes[2 * node].Union(_nodes[2 * node + 1]);
        }
        cancellationToken.ThrowIfCancellationRequested();
    }

    internal Bounds3d GetFaceBounds(int face) => _nodes[_leavesByFace[face]];

    internal void Update(int face, Bounds3d bounds)
    {
        var node = _leavesByFace[face];
        while (_nodes[node] != bounds)
        {
            _nodes[node] = bounds;
            if (node == 1)
                break;
            node /= 2;
            bounds = _nodes[2 * node].Union(_nodes[2 * node + 1]);
        }
    }

    internal bool AnyOverlap(Bounds3d bounds, double padding, Func<int, bool> predicate, CancellationToken cancellationToken)
    {
        var node = 1;
        var visited = 0;
        while (true)
        {
            CheckStride(visited++, cancellationToken);
            var current = _nodes[node];
            if (!current.IsInitial && Overlaps(bounds, current, padding))
            {
                if (node < _firstLeaf)
                {
                    node *= 2;
                    continue;
                }
                if (node - _firstLeaf < _facesBySlot.Length && predicate(_facesBySlot[node - _firstLeaf]))
                    return true;
            }
            while (node > 1 && (node & 1) != 0)
                node /= 2;
            if (node == 1)
                return false;
            node++;
        }
    }

    internal static Bounds3d TriangleBounds(Point3d a, Point3d b, Point3d c) => a.IsFinite && b.IsFinite && c.IsFinite
        ? new Bounds3d(a, b).Include(c)
        : Bounds3d.Unbounded;

    internal static bool Overlaps(Bounds3d a, Bounds3d b, double padding)
    {
        if (!(padding >= 0 && double.IsFinite(padding)))
            return true;
        var (aMin, aMax, bMin, bMax) = (a.Min, a.Max, b.Min, b.Max);
        return aMin.X - padding <= bMax.X && bMin.X - padding <= aMax.X &&
            aMin.Y - padding <= bMax.Y && bMin.Y - padding <= aMax.Y &&
            aMin.Z - padding <= bMax.Z && bMin.Z - padding <= aMax.Z;
    }

    private static void Arrange(Span<int> ids, Bounds3d[] boxes, CancellationToken cancellationToken)
    {
        if (ids.Length <= 1)
            return;
        cancellationToken.ThrowIfCancellationRequested();
        var merged = Bounds3d.Empty;
        foreach (var id in ids)
            merged = merged.Union(boxes[id]);
        var size = merged.Max.OffsetFrom(merged.Min);
        var axis = size.X >= size.Y && size.X >= size.Z ? 0 : size.Y >= size.Z ? 1 : 2;
        ids.Sort((a, b) =>
        {
            var first = Midpoint(boxes[a], axis);
            var second = Midpoint(boxes[b], axis);
            var comparison = first.CompareTo(second);
            return comparison != 0 ? comparison : a.CompareTo(b);
        });
        var half = ids.Length / 2;
        Arrange(ids[..half], boxes, cancellationToken);
        Arrange(ids[half..], boxes, cancellationToken);

        static double Midpoint(Bounds3d box, int axis)
        {
            var interval = axis == 0 ? box.X : axis == 1 ? box.Y : box.Z;
            return interval.Min * .5 + interval.Max * .5;
        }
    }

    private static void CheckStride(int index, CancellationToken cancellationToken)
    {
        if ((index & 4095) == 0)
            cancellationToken.ThrowIfCancellationRequested();
    }
}
