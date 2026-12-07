// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/bore_copies.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The axial interval and maximum radial distance measured at a set of face edge endpoints.</summary>
/// <param name="AxialSpan">The lowest and highest endpoint levels.</param>
/// <param name="RadialReach">The greatest endpoint distance from the axis.</param>
public readonly record struct BoreFaceExtent(ParameterInterval AxialSpan, double RadialReach);

/// <summary>The neighboring face runs along a closed face boundary.</summary>
/// <param name="GroupRuns">Successive runs adjacent to faces of the selected group.</param>
/// <param name="OutsideRuns">Successive runs adjacent to outside faces or open edges.</param>
/// <param name="ClosesAtSeam">Whether a self-adjacent edge splits the source loop at this boundary.</param>
public readonly record struct BoreBoundaryRuns(int GroupRuns, int OutsideRuns, bool ClosesAtSeam);

/// <summary>Measures bore copies and the geometric boundaries of their portable faces.</summary>
public static class BoreOperations
{
    /// <inheritdoc cref="BoreGeometry.GetRelation"/>
    public static BoreRelation GetRelation(BoreDefinition first, BoreDefinition second) => BoreGeometry.GetRelation(first, second);

    /// <inheritdoc cref="BoreGeometry.GetAxisSense"/>
    public static BoreAxisSense GetAxisSense(Vector3d first, Vector3d second) => BoreGeometry.GetAxisSense(first, second);

    /// <inheritdoc cref="BoreGeometry.GetAxialLevel"/>
    public static double GetAxialLevel(Point3d origin, Vector3d axis, Point3d point) => BoreGeometry.GetAxialLevel(origin, axis, point);

    /// <inheritdoc cref="BoreGeometry.GetRadialDistance"/>
    public static double GetRadialDistance(Point3d origin, Vector3d axis, Point3d point) => BoreGeometry.GetRadialDistance(origin, axis, point);

    /// <summary>Measures the axial and radial extent of the edge endpoints bounding selected faces.</summary>
    /// <param name="record">The portable body containing the selected faces.</param>
    /// <param name="faces">Indices in the face table.</param>
    /// <param name="origin">The zero reference for axial levels.</param>
    /// <param name="axis">A unit direction of the measurement axis.</param>
    /// <param name="extent">The interval and radial reach on success.</param>
    /// <returns>True when there is at least one edge with valid endpoints and every selected reference is valid.</returns>
    /// <remarks>A curved rim can extend past its endpoints. Singular point loops do not contribute.</remarks>
    public static bool TryGetFaceExtent(BrepRecord record, ReadOnlySpan<int> faces, Point3d origin, Vector3d axis, out BoreFaceExtent extent)
    {
        ArgumentNullException.ThrowIfNull(record);
        extent = default;
        if (record.Edges.IsDefault || record.Vertices.IsDefault)
            return false;
        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        var reach = 0d;
        foreach (var face in faces)
        {
            if (!TryReadFaceLoops(record, face, out var loops))
                return false;
            foreach (var loop in loops)
                foreach (var trim in loop.Trims)
                {
                    if (trim.Edge is not int edgeIndex)
                        continue;
                    if ((uint)edgeIndex >= (uint)record.Edges.Length || record.Edges[edgeIndex] is not { } edge ||
                        !Take(edge.StartVertex) || !Take(edge.EndVertex))
                        return false;
                }
        }
        if (!double.IsFinite(min) || !double.IsFinite(max) || !double.IsFinite(reach))
            return false;
        extent = new(new(min, max), reach);
        return true;

        bool Take(int? index)
        {
            if (index is not int vertex || (uint)vertex >= (uint)record.Vertices.Length || record.Vertices[vertex] is not { } row)
                return false;
            var point = new Point3d(row.Point.X, row.Point.Y, row.Point.Z);
            var level = GetAxialLevel(origin, axis, point);
            min = Math.Min(min, level);
            max = Math.Max(max, level);
            reach = Math.Max(reach, GetRadialDistance(origin, axis, point));
            return true;
        }
    }

    /// <summary>Counts the distinct neighbor runs along each closed boundary of a portable face.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="face">The face index in the body.</param>
    /// <param name="group">The face indices considered part of the bore.</param>
    /// <param name="boundaries">The counts sorted by group runs, outside runs, and seam closure.</param>
    /// <returns>True when the face and its used references can be read.</returns>
    /// <remarks>Successive edges against the same neighbor count once. Self-adjacent seams split the source loop into closed
    /// boundaries, and point loops contribute no boundary. The recorded radial lists are optional.</remarks>
    public static bool TryGetFaceBoundaryRuns(BrepRecord record, int face, ReadOnlySpan<int> group, out ImmutableArray<BoreBoundaryRuns> boundaries)
    {
        ArgumentNullException.ThrowIfNull(record);
        boundaries = [];
        if (record.Edges.IsDefault || !TryReadFaceLoops(record, face, out var loops))
            return false;
        var links = new Dictionary<int, Neighbor>();
        var missing = new HashSet<int>();
        foreach (var loop in loops)
            foreach (var trim in loop.Trims)
            {
                if (trim.Edge is not int edge)
                    continue;
                if ((uint)edge >= (uint)record.Edges.Length || record.Edges[edge] is not { } row)
                    return false;
                if (!links.TryAdd(edge, default))
                    continue;
                if (row.Uses is { } uses && !uses.IsDefault)
                {
                    var neighbor = default(Neighbor);
                    foreach (var use in uses)
                    {
                        if ((uint)use.Face >= (uint)record.Faces.Length)
                            return false;
                        neighbor = neighbor.Add(use.Face, face, group);
                    }
                    links[edge] = neighbor;
                }
                else
                    missing.Add(edge);
            }
        if (missing.Count > 0)
            for (var f = 0; f < record.Faces.Length; f++)
                if (TryReadFaceLoops(record, f, out var owned))
                    foreach (var loop in owned)
                        foreach (var trim in loop.Trims)
                            if (trim.Edge is int edge && missing.Contains(edge))
                                links[edge] = links[edge].Add(f, face, group);

        List<BoreBoundaryRuns> result = [];
        foreach (var loop in loops)
        {
            var marks = loop.Trims.Where(t => t.Edge.HasValue).Select(t => links[t.Edge!.Value]).ToArray();
            var seam = Array.FindIndex(marks, static mark => mark.IsSeam);
            var first = default((bool InGroup, int? Face)?);
            var last = first;
            var inside = 0;
            var outside = 0;
            for (var i = 0; i < marks.Length; i++)
            {
                var mark = marks[(seam + 1 + i) % marks.Length];
                if (mark.IsSeam)
                {
                    AddBoundary();
                    continue;
                }
                var run = mark.Run;
                if (last == run)
                    continue;
                first ??= run;
                last = run;
                if (run.InGroup)
                    inside++;
                else
                    outside++;
            }
            AddBoundary();

            void AddBoundary()
            {
                if (inside + outside == 0)
                    return;
                var joins = inside + outside > 1 && first == last;
                result.Add(new(inside - (joins && last!.Value.InGroup ? 1 : 0),
                    outside - (joins && !last!.Value.InGroup ? 1 : 0), seam >= 0));
                (first, last, inside, outside) = (null, null, 0, 0);
            }
        }
        boundaries = [.. result.OrderBy(r => r.GroupRuns).ThenBy(r => r.OutsideRuns).ThenBy(r => r.ClosesAtSeam)];
        return true;
    }

    private static bool TryReadFaceLoops(BrepRecord record, int index, out LoopRecord[] loops)
    {
        loops = [];
        if (record.Faces.IsDefault || record.Loops.IsDefault || (uint)index >= (uint)record.Faces.Length ||
            record.Faces[index] is not { } face || face.Loops.IsDefault)
            return false;
        loops = new LoopRecord[face.Loops.Length];
        for (var i = 0; i < loops.Length; i++)
        {
            var number = face.Loops[i];
            if ((uint)number >= (uint)record.Loops.Length || record.Loops[number] is not { } loop || loop.Trims.IsDefault)
                return false;
            loops[i] = loop;
        }
        return true;
    }

    private readonly record struct Neighbor(int Count, int? Other, int? InGroup)
    {
        internal bool IsSeam => Count > 1 && !Other.HasValue;
        internal (bool InGroup, int? Face) Run => InGroup is int face ? (true, face) : (false, Other);

        internal Neighbor Add(int occurrence, int owner, ReadOnlySpan<int> group)
        {
            if (occurrence == owner)
                return this with { Count = Count + 1 };
            var other = Math.Min(Other ?? occurrence, occurrence);
            var inside = group.Contains(occurrence) ? Math.Min(InGroup ?? occurrence, occurrence) : InGroup;
            return new(Count + 1, other, inside);
        }
    }
}
