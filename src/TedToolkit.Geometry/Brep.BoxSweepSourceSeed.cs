// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts box_faces, sweep_whole, and TranslationalSweepGeometry::edge_sweep_higher.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record BoxSweepSourceSeed(BrepVertexId[] Vertices, BrepEdgeId[] Edges, BrepEdgeUseReference[][] FaceTrims);

    private readonly record struct BoxSweepWallEdge(BrepEdgeId Edge, BrepVertexId SameSideStart, BrepVertexId OppositeSideStart,
        bool SameSideIncreasing);

    private sealed record BoxSweepWallSeed(BrepVertexId[] Vertices, BoxSweepWallEdge[] Edges, BrepFaceUse[] Sides);

    private BoxSweepSourceSeed? ReadBoxSweepSourceSeed()
    {
        if (_faces.Length != 6 || _vertices.Length != 8 || _edges.Length != 12 ||
            !_edges.Select(edge => edge.HeldEdgeOrder?.OriginalOrder).ToHashSet().SetEquals(Enumerable.Range(0, 12).Select(rank => (int?)rank)))
            return null;

        var byFace = new BrepEdgeUseReference[_faces.Length][];
        var seenVertices = new HashSet<BrepVertexId>();
        var seenEdges = new HashSet<BrepEdgeId>();
        var vertices = new List<BrepVertexId>(_vertices.Length);
        var edges = new List<BrepEdgeId>(_edges.Length);
        for (var index = 0; index < _faces.Length; index++)
        {
            var face = _faces[index];
            if (face.Loops.Length != 1 || face.Plane is null)
                return null;
            var boundary = GetLoop(face.Loops[0]);
            if (boundary.TrimCount != 4)
                return null;

            // CreateBox's inward-face chart swaps preserve the source's starting vertex.
            // The three untransposed charts start at the closing edge of AddRectangle's loop.
            var anchor = face.FirstSideIsReversed ? 0 : boundary.TrimCount - 1;
            var ordered = byFace[index] = new BrepEdgeUseReference[boundary.TrimCount];
            for (var ordinal = 0; ordinal < ordered.Length; ordinal++)
            {
                var position = (anchor + ordinal) % ordered.Length;
                var trim = boundary.GetTrim(position);
                if (trim.Edge is not { } id)
                    return null;
                var edge = GetEdge(id);
                if ((trim.IsReversed ? edge.EndVertex : edge.StartVertex) is not { } first)
                    return null;
                ordered[ordinal] = new(new(index), 0, position, trim.IsReversed);
                if (seenVertices.Add(first))
                    vertices.Add(first);
                if (seenEdges.Add(id))
                    edges.Add(id);
            }
        }
        return new([.. vertices], [.. edges], byFace);
    }

    private static BoxSweepWallSeed ReadBoxSweepWallSeed(BrepTranslatedEdgeSheet wall, bool reverseProfile)
    {
        // Native MakeFace receives the four bounded curves in this order and uses the specified
        // orientations. The first edge is opposite, so the high end is allocated first.
        var near = wall.Sheet.GetEdge(wall.SourceBoundary);
        var firstRail = reverseProfile ? wall.EndRail!.Value : wall.StartRail;
        var lastRail = reverseProfile ? wall.StartRail : wall.EndRail!.Value;
        var first = ReadRail(firstRail);
        var last = ReadRail(lastRail);
        return new([last.Near, first.Near, first.Far, last.Far],
            [new(wall.SourceBoundary, last.Near, first.Near, false), new(firstRail, first.Near, first.Far, true),
                new(wall.TranslatedBoundary, first.Far, last.Far, true), new(lastRail, last.Far, last.Near, false)],
            [new(new(0), reverseProfile), new(new(0), !reverseProfile)]);

        (BrepVertexId Near, BrepVertexId Far) ReadRail(BrepEdgeId id)
        {
            var rail = wall.Sheet.GetEdge(id);
            var start = rail.StartVertex!.Value;
            var end = rail.EndVertex!.Value;
            return start == near.StartVertex || start == near.EndVertex ? (start, end) : (end, start);
        }
    }
}
