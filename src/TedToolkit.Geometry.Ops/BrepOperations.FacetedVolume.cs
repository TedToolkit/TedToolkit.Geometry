// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/faceted.rs and the polygonal volume query.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Computes the signed volume of a closed planar-faced record directly from its edge loops.</summary>
    /// <param name="record">A B-rep whose face shells have planar supports and straight, paired edges.</param>
    /// <param name="volume">The enclosed signed volume in cubic model units, with the sign given by the stored shell orientations.</param>
    /// <returns>True for a closed, consistently oriented faceted record with a finite volume.</returns>
    public static bool TryGetFacetedVolume(BrepRecord? record, out double volume)
    {
        volume = default;
        if (record is null || record.Version != BrepRecord.CurrentVersion || record.Vertices.IsDefaultOrEmpty || record.Edges.IsDefaultOrEmpty || record.Loops.IsDefaultOrEmpty ||
            record.Faces.IsDefaultOrEmpty || record.Shells.IsDefaultOrEmpty)
            return false;

        var vertices = new Point3d[record.Vertices.Length];
        var bounds = Bounds3d.Empty;
        for (var i = 0; i < vertices.Length; i++)
        {
            if (record.Vertices[i] is not { } vertex)
                return false;
            var point = new Point3d(vertex.Point.X, vertex.Point.Y, vertex.Point.Z);
            if (!point.IsFinite)
                return false;
            vertices[i] = point;
            bounds = bounds.Include(point);
        }
        foreach (var edge in record.Edges)
        {
            if (edge is null || !IsFacetedEdge(edge) || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                (uint)start >= vertices.Length || (uint)end >= vertices.Length || start == end || vertices[start] == vertices[end] ||
                (edge.Uses is { } uses && (uses.IsDefault || uses.Length != 2)))
                return false;
        }

        var centre = bounds.Min.Midpoint(bounds.Max);
        var scale = Math.Max(bounds.Max.OffsetFrom(centre).MaximumMagnitude, bounds.Min.OffsetFrom(centre).MaximumMagnitude);
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;
        var positions = new Vector3d[vertices.Length];
        for (var i = 0; i < positions.Length; i++)
            positions[i] = vertices[i].OffsetFrom(centre).Divide(scale);

        var visited = new bool[record.Faces.Length];
        var edgeRuns = new byte[record.Edges.Length];
        var sum = new CompensatedSum();
        foreach (var shell in record.Shells)
        {
            if (shell is null || shell.Vertex.HasValue || shell.Faces.IsDefaultOrEmpty)
                return false;
            foreach (var use in shell.Faces)
            {
                if ((uint)use.Face >= visited.Length || visited[use.Face] || record.Faces[use.Face] is not { Plane: not null } face || face.Loops.IsDefaultOrEmpty)
                    return false;
                visited[use.Face] = true;
                foreach (var index in face.Loops)
                {
                    if ((uint)index >= record.Loops.Length || record.Loops[index] is not { Vertex: null } loop || loop.Trims.IsDefault || loop.Trims.Length < 3 ||
                        !TryAddFacetedLoop(record, positions, edgeRuns, loop, use.IsReversed, ref sum))
                        return false;
                }
            }
        }
        if (visited.Any(seen => !seen) || edgeRuns.Any(runs => runs != 3))
            return false;

        var length = ScaledNumber.From(scale);
        var measured = ScaledNumber.From(sum.Value).Multiply(length).Multiply(length).Multiply(length).ToDouble();
        if (!double.IsFinite(measured))
            return false;
        volume = measured;
        return true;
    }

    private static bool TryAddFacetedLoop(BrepRecord record, Vector3d[] positions, byte[] edgeRuns, LoopRecord loop, bool faceReversed,
        ref CompensatedSum sum)
    {
        var first = -1;
        var previousVertex = -1;
        var previousEnd = -1;
        var area = default(Vector3d);
        // The shell's stored uses point inward. The pyramid sum uses their outward orientation.
        var sign = faceReversed ? 1.0 / 6 : -1.0 / 6;
        foreach (var trim in loop.Trims)
        {
            if (trim is not { Edge: { } index, SingularVertex: null } || (uint)index >= edgeRuns.Length)
                return false;
            var flag = trim.IsReversed == faceReversed ? (byte)2 : (byte)1;
            if ((edgeRuns[index] & flag) != 0)
                return false;
            edgeRuns[index] |= flag;

            var edge = record.Edges[index];
            var from = (trim.IsReversed ? edge.EndVertex : edge.StartVertex)!.Value;
            var to = (trim.IsReversed ? edge.StartVertex : edge.EndVertex)!.Value;
            if (first < 0)
                first = from;
            else if (from != previousEnd)
                return false;
            else if (previousVertex != first)
            {
                var anchor = positions[first];
                var a = positions[previousVertex];
                var b = positions[from];
                area = area.Add(a.Subtract(anchor).Cross(b.Subtract(anchor)));
                sum.Add(sign * anchor.Dot(a.Cross(b)));
            }
            previousVertex = from;
            previousEnd = to;
        }
        return previousEnd == first && area != default;
    }

    private static bool IsFacetedEdge(EdgeRecord edge) => edge.Curve is SegmentRecord || edge.CurveLabel is SegmentRecord ||
        edge.Curve is SplineCurveRecord { Degree: 1, Controls.Length: 2 };
}
