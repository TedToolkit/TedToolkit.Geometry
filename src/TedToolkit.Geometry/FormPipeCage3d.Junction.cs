// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_pipe/junction.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An existing pipe collar and its direction away from a junction.</summary>
/// <param name="Direction">The outward branch direction.</param>
/// <param name="Ring">The existing branch control indices in section order.</param>
/// <param name="Radius">The branch radius.</param>
/// <param name="ReverseRing">Whether the attachment consumes the ring in reverse order.</param>
public readonly record struct FormPipeJunctionPort3d(Vector3d Direction, ImmutableArray<int> Ring, double Radius, bool ReverseRing = false);

/// <summary>The controls and faces added by one pipe junction.</summary>
/// <param name="AddedControls">New coordinates in append order.</param>
/// <param name="AddedFaces">Oriented quads indexing the complete cage after appending the new controls.</param>
public sealed record FormPipeJunctionGeometry3d(ImmutableArray<Point3d> AddedControls, ImmutableArray<CageQuad> AddedFaces);

public static partial class FormPipeCage3d
{
    /// <summary>Builds a quad junction between three to six ordered branch rings.</summary>
    /// <param name="controls">The original cage controls, including the branch rings.</param>
    /// <param name="faceCount">The number of existing faces in the original cage.</param>
    /// <param name="center">The center of the junction.</param>
    /// <param name="ports">The branch ports in their stable source order.</param>
    /// <param name="sectionDensity">The shared ring density from one through twelve.</param>
    /// <param name="junction">The added positions and faces on success. Existing indices are preserved.</param>
    public static bool TryBuildJunction(ReadOnlySpan<Point3d> controls, int faceCount, Point3d center,
        ReadOnlySpan<FormPipeJunctionPort3d> ports, int sectionDensity, [NotNullWhen(true)] out FormPipeJunctionGeometry3d? junction)
    {
        junction = null;
        if (ports.Length is < 3 or > 6 || sectionDensity is < 1 or > 12 || !center.IsFinite ||
            controls.Length > FormControlCage3d.MaximumControls || faceCount is < 0 or > FormControlCage3d.MaximumFaces)
            return false;
        var newFaces = (96 - 4 * ports.Length) * sectionDensity * sectionDensity;
        if (faceCount + newFaces > FormControlCage3d.MaximumFaces)
            return false;
        var ringSize = 8 * sectionDensity;
        var ringVertices = new HashSet<int>();
        var outerRadius = 0d;
        foreach (var port in ports)
        {
            if (!port.Direction.IsFinite || port.Radius is not (>= .05 and <= 5_000) ||
                port.Ring.IsDefault || port.Ring.Length != ringSize)
                return false;
            foreach (var index in port.Ring)
                if ((uint)index >= (uint)controls.Length || !controls[index].IsFinite || !ringVertices.Add(index))
                    return false;
            outerRadius = Math.Max(outerRadius, port.Radius);
        }
        Span<int> assigned = stackalloc int[ports.Length];
        Span<int> candidate = stackalloc int[ports.Length];
        var best = double.NegativeInfinity;
        ReadOnlySpan<Vector3d> axes = [new(1, 0, 0), new(-1, 0, 0), new(0, 1, 0), new(0, -1, 0), new(0, 0, 1), new(0, 0, -1)];
        AssignPorts(ports, axes, 0, 0, 0, candidate, assigned, ref best);
        if (!(best > double.NegativeInfinity))
            return false;

        var low = sectionDensity;
        var high = 3 * low;
        var size = 4 * low;
        var vertexIndices = new Dictionary<(int X, int Y, int Z), int>();
        var sphere = new List<Point3d>();
        var quads = new CageQuad[newFaces];
        var faceIndex = 0;
        for (var axis = 0; axis < 6; axis++)
        {
            var occupied = assigned.Contains(axis);
            for (var j = 0; j < size; j++)
            for (var i = 0; i < size; i++)
            {
                if (occupied && low <= i && i < high && low <= j && j < high)
                    continue;
                quads[faceIndex++] = new(GetIndex(axis, i, j), GetIndex(axis, i + 1, j),
                    GetIndex(axis, i + 1, j + 1), GetIndex(axis, i, j + 1));
            }
        }
        var mapped = new int[sphere.Count];
        Array.Fill(mapped, -1);
        Span<int> wire = stackalloc int[ringSize];
        for (var i = 0; i < ports.Length; i++)
        {
            if (!TryGetCollar(vertexIndices, assigned[i], low, high, size, wire) ||
                !TryMatchCollar(ports[i], wire, sphere, controls, mapped))
                return false;
        }
        var pointCount = sphere.Count - ringVertices.Count;
        if (controls.Length + pointCount > FormControlCage3d.MaximumControls)
            return false;
        var added = ImmutableArray.CreateBuilder<Point3d>(pointCount);
        for (var i = 0; i < sphere.Count; i++)
        {
            if (mapped[i] >= 0)
                continue;
            var point = sphere[i];
            if (!point.IsFinite)
                return false;
            mapped[i] = controls.Length + added.Count;
            added.Add(point);
        }
        var faces = ImmutableArray.CreateBuilder<CageQuad>(quads.Length);
        foreach (var face in quads)
            faces.Add(new(mapped[face.A], mapped[face.B], mapped[face.C], mapped[face.D]));
        junction = new(added.MoveToImmutable(), faces.MoveToImmutable());
        return true;

        int GetIndex(int axis, int i, int j)
        {
            var key = GridKey(axis, i, j, size);
            if (vertexIndices.TryGetValue(key, out var found))
                return found;
            var direction = new Vector3d(key.X, key.Y, key.Z).Scale(2d / size).Subtract(new(1, 1, 1));
            FormCurveGeometry3d.TryGetSegmentDirection(direction, out var unit);
            var index = sphere.Count;
            vertexIndices.Add(key, index);
            sphere.Add(center.Along(unit, outerRadius * 1.35));
            return index;
        }
    }

    /// <summary>Appends a junction to a branch cage, preserving its original controls and faces.</summary>
    public static bool TryAttachJunction(FormControlCage3d branches, Point3d center, ReadOnlySpan<FormPipeJunctionPort3d> ports,
        int sectionDensity, [NotNullWhen(true)] out FormControlCage3d? cage)
    {
        ArgumentNullException.ThrowIfNull(branches);
        cage = null;
        if (!TryBuildJunction(branches.Controls, branches.Faces.Length, center, ports, sectionDensity, out var patch))
            return false;
        var points = new Point3d[branches.Controls.Length + patch.AddedControls.Length];
        branches.Controls.CopyTo(points);
        patch.AddedControls.AsSpan().CopyTo(points.AsSpan(branches.Controls.Length));
        var faces = new CageQuad[branches.Faces.Length + patch.AddedFaces.Length];
        branches.Faces.CopyTo(faces);
        patch.AddedFaces.AsSpan().CopyTo(faces.AsSpan(branches.Faces.Length));
        cage = new(points, faces);
        return true;
    }

    private static void AssignPorts(ReadOnlySpan<FormPipeJunctionPort3d> ports, ReadOnlySpan<Vector3d> axes, int index,
        int used, double score, Span<int> candidate, Span<int> assigned, ref double best)
    {
        if (index == ports.Length)
        {
            if (score > best)
            {
                best = score;
                candidate.CopyTo(assigned);
            }
            return;
        }
        for (var axis = 0; axis < axes.Length; axis++)
        {
            var flag = 1 << axis;
            if ((used & flag) != 0)
                continue;
            candidate[index] = axis;
            AssignPorts(ports, axes, index + 1, used | flag, score + ports[index].Direction.Dot(axes[axis]), candidate, assigned, ref best);
        }
    }

    private static (int X, int Y, int Z) GridKey(int axis, int i, int j, int size) => axis switch
    {
        0 => (size, i, j),
        1 => (0, j, i),
        2 => (i, size, size - j),
        3 => (i, 0, j),
        4 => (i, j, size),
        _ => (j, i, 0),
    };

    private static bool TryGetCollar(Dictionary<(int X, int Y, int Z), int> vertices,
        int axis, int low, int high, int size, Span<int> wire)
    {
        var count = high - low;
        for (var i = 0; i < count; i++)
        {
            if (!vertices.TryGetValue(GridKey(axis, low + i, low, size), out wire[i]) ||
                !vertices.TryGetValue(GridKey(axis, high, low + i, size), out wire[count + i]) ||
                !vertices.TryGetValue(GridKey(axis, high - i, high, size), out wire[2 * count + i]) ||
                !vertices.TryGetValue(GridKey(axis, low, high - i, size), out wire[3 * count + i]))
                return false;
        }
        return true;
    }

    private static bool TryMatchCollar(FormPipeJunctionPort3d port, ReadOnlySpan<int> wire, List<Point3d> local,
        ReadOnlySpan<Point3d> original, Span<int> mapped)
    {
        var ring = port.Ring.AsSpan();
        var best = double.PositiveInfinity;
        var shift = -1;
        for (var phase = 0; phase < ring.Length; phase++)
        {
            var distance = 0d;
            for (var i = 0; i < wire.Length; i++)
            {
                var slot = RingSlot(port.ReverseRing, phase, i, ring.Length);
                distance += local[wire[i]].OffsetFrom(original[ring[slot]]).LengthSquared;
            }
            if (distance < best)
            {
                shift = phase;
                best = distance;
            }
        }
        if (shift < 0)
            return false;
        for (var i = 0; i < wire.Length; i++)
        {
            var vertex = wire[i];
            if (mapped[vertex] >= 0)
                return false;
            mapped[vertex] = ring[RingSlot(port.ReverseRing, shift, i, ring.Length)];
        }
        return true;
    }

    private static int RingSlot(bool reverse, int shift, int index, int count) =>
        (reverse ? shift + count - index : shift + index) % count;
}
