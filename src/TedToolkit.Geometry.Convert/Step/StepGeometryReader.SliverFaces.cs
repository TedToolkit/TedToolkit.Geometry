// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the paired-edge sliver collapse in solidcore-step/src/assembly/slivers.rs.

using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int ShortSliverEdgeSubdivisions = 64;

    // A zero-length LINE is invalid as a normal EDGE_CURVE. During a repair only, use a
    // temporary constant spline for each collapsed end of the unique candidate strip.
    private ulong PreparePointLineSliver(ulong id, IReadOnlyList<StepShellDefinition> shells, StepFaceTopology topology)
    {
        if (ReadPointLine(id) is not { } firstLine)
            throw new StepGeometryException(id, "The refused edge is not a collapsed straight end of a sliver.");

        (ulong Face, StepEdgeCurve Other)? candidate = null;
        foreach (var shell in shells)
        {
            if (!shell.IsClosed || shell.FaceIds.Length > MaximumFacesPerImportedBody)
                continue;
            foreach (var faceId in shell.FaceIds)
            {
                var face = ReadData(() => _geometryRecords.ReadTopologyFace(faceId));
                if (face.Bounds is not [{ Loop: StepTopologyLoop.Edges { Uses: [_, _, _, _] } boundary }])
                    continue;
                var edges = boundary.Uses.Select(use => use.EdgeId).ToArray();
                var first = Array.IndexOf(edges, id);
                if (first < 0 || edges.Distinct().Count() != edges.Length)
                    continue;
                var opposite = edges[(first + 2) % edges.Length];
                if (ReadPointLine(opposite) is not { } other)
                    continue;
                if (candidate.HasValue)
                    throw new StepGeometryException(id, "The collapsed line belongs to more than one candidate sliver.");
                candidate = (face.BasisId, other);
            }
        }

        if (candidate is not { } strip)
            throw new StepGeometryException(id, "The collapsed line does not bound a four-edge sliver.");
        topology.PointLines ??= [];
        if (!topology.PointLines.TryAdd(id, firstLine) || !topology.PointLines.TryAdd(strip.Other.Id, strip.Other))
            throw new StepGeometryException(id, "The collapsed line is already assigned to a sliver.");
        return strip.Face;
    }

    private StepEdgeCurve? ReadPointLine(ulong id)
    {
        var edge = ReadData(() => _geometryRecords.ReadTopologyEdge(id));
        if (edge.StartVertexId == edge.EndVertexId || RequireEntity(edge.CurveId).Name != "LINE")
            return null;
        var start = ReadEdgeVertex(edge.StartVertexId);
        var end = ReadEdgeVertex(edge.EndVertexId);
        if (start.Point != end.Point || ReadAnalyticCurve(edge.CurveId) is not Line3d line ||
            !(line.ClosestPointTo(start.Point).Distance <= GetFaceTolerance(id)))
            return null;
        return new(id, new BSplineCurve(1, [start.Point, start.Point], [0, 0, 1, 1]),
            new(0, 1), start, end, false, false);
    }

    private bool TryCollapseStepSliver(ulong id, IReadOnlyList<StepShellDefinition> definitions,
        StepFaceDefinition[][] shells, StepFaceTopology topology, bool canCollapseZeroAreaFace)
    {
        var candidateShell = Array.FindIndex(shells, shell => shell.Any(face => face.Id == id));
        if (candidateShell < 0 || !definitions[candidateShell].IsClosed || shells[candidateShell].Length < 2)
            return false;
        var candidate = shells[candidateShell].Single(face => face.Id == id);
        if (candidate.Bounds.Vertices.Count != 0 || candidate.Bounds.Edges is not [var loop] || loop.Length < 2)
            return false;

        var tolerance = GetFaceTolerance(id);
        var parents = new Dictionary<int, int>();
        var shorts = new HashSet<int>();
        var longs = new List<FaceBoundaryUse>();
        foreach (var use in loop)
        {
            var edge = topology.Edges[use.Edge];
            var a = edge.StartVertex!.Value;
            var b = edge.EndVertex!.Value;
            var modeled = topology.Modeled[use.Edge];
            var chord = Read(topology.Vertex(a).Point).OffsetFrom(Read(topology.Vertex(b).Point)).Length;
            if (chord > tolerance ||
                !modeled.Curve.TryProveLengthAtMost(modeled.Interval, tolerance, out var within, ShortSliverEdgeSubdivisions) ||
                !within)
            {
                longs.Add(use);
                continue;
            }
            if (!shorts.Add(use.Edge))
                return false;
            var rootA = Root(a);
            var rootB = Root(b);
            if (rootA != rootB)
                parents[Math.Max(rootA, rootB)] = Math.Min(rootA, rootB);
        }

        var merged = parents.Keys.ToDictionary(vertex => vertex, Root);
        foreach (var (vertex, representative) in merged)
            if (Read(topology.Vertex(vertex).Point).OffsetFrom(Read(topology.Vertex(representative).Point)).Length > tolerance)
                return false;

        var pairs = new List<SliverSidePair>();
        HashSet<int> sharedSides;
        if (longs.Count == 0)
        {
            if (!canCollapseZeroAreaFace || merged.Count == 0)
                return false;
            sharedSides = shorts;
        }
        else
        {
            if (!canCollapseZeroAreaFace && longs.Count != 2)
                return false;
            sharedSides = [];
            foreach (var group in longs.GroupBy(use =>
                     {
                         var start = FirstVertex(use);
                         var end = EndVertex(use);
                         return (First: Math.Min(start, end), Last: Math.Max(start, end));
                     }))
            {
                if (group.Key.First == group.Key.Last || group.Take(3).ToArray() is not [var first, var second] ||
                    first.Edge == second.Edge || FirstVertex(first) == FirstVertex(second))
                    return false;
                var keep = Math.Min(first.Edge, second.Edge);
                var drop = Math.Max(first.Edge, second.Edge);
                var reverse = Root(topology.Edges[keep].StartVertex!.Value) != Root(topology.Edges[drop].StartVertex!.Value);
                if (!TryCertifySliverSides(topology.Modeled[keep], topology.Modeled[drop], reverse, tolerance, out var distance))
                    return false;
                pairs.Add(new(keep, drop, reverse, distance));
                sharedSides.Add(keep);
                sharedSides.Add(drop);
            }
        }

        var neighbors = new Dictionary<int, ulong>();
        for (var i = 0; i < shells.Length; i++)
        {
            foreach (var face in shells[i])
            {
                if (face.Id == id)
                    continue;
                foreach (var boundary in face.Bounds.Edges)
                {
                    if (boundary.All(use => shorts.Contains(use.Edge)))
                        return false;
                    foreach (var use in boundary)
                    {
                        if (sharedSides.Contains(use.Edge) && (i != candidateShell || !neighbors.TryAdd(use.Edge, face.Id)))
                            return false;
                        if (shorts.Contains(use.Edge))
                            continue;
                        var edge = topology.Edges[use.Edge];
                        if (edge.StartVertex != edge.EndVertex && Root(edge.StartVertex!.Value) == Root(edge.EndVertex!.Value))
                            return false;
                    }
                }
            }
        }
        if (neighbors.Count != sharedSides.Count || pairs.Any(sides => neighbors[sides.Keep] == neighbors[sides.Drop]))
            return false;

        for (var i = 0; i < shells.Length; i++)
        {
            var remaining = new List<StepFaceDefinition>(shells[i].Length);
            foreach (var face in shells[i])
            {
                if (face.Id == id)
                    continue;
                var edgeLoops = face.Bounds.Edges
                    .Select(boundary => boundary.Where(use => !shorts.Contains(use.Edge)).ToArray()).ToList();
                remaining.Add(face with { Bounds = face.Bounds with { Edges = edgeLoops } });
            }
            shells[i] = remaining.ToArray();
        }

        topology.CollapseSliverAdjacencies(shells.SelectMany(shell => shell).Select(face => face.Bounds),
            merged, pairs);
        return true;

        int Root(int vertex)
        {
            while (parents.TryGetValue(vertex, out var parent))
                vertex = parent;
            return vertex;
        }

        int FirstVertex(FaceBoundaryUse use)
        {
            var edge = topology.Edges[use.Edge];
            return Root((use.IsReversed ? edge.EndVertex : edge.StartVertex)!.Value);
        }

        int EndVertex(FaceBoundaryUse use)
        {
            var edge = topology.Edges[use.Edge];
            return Root((use.IsReversed ? edge.StartVertex : edge.EndVertex)!.Value);
        }
    }

    private readonly record struct SliverSidePair(int Keep, int Drop, bool Reverse, double Distance);

    private static bool TryCertifySliverSides(SurfaceBoundaryEdge first, SurfaceBoundaryEdge second,
        bool reverse, double tolerance, out double distance)
    {
        if (first.Curve.TryBoundCorrespondenceGap(first.Interval, second.Curve, second.Interval, out distance, reverse) &&
            distance <= tolerance)
            return true;
        var firstTraversal = (first.Interval.Min, first.Interval.Max);
        var secondTraversal = reverse ? (second.Interval.Max, second.Interval.Min) : (second.Interval.Min, second.Interval.Max);
        distance = tolerance;
        return first.Curve.CanCertifyPairedPath(firstTraversal, second.Curve, secondTraversal, tolerance);
    }

    private sealed partial class StepFaceTopology
    {
        internal Dictionary<ulong, StepEdgeCurve>? PointLines { get; set; }

        internal StepEdgeUse ReadBoundaryEdge(ulong id)
        {
            if (PointLines is null)
                return reader.ReadEdgeUse(id);
            var use = ReadData(() => reader._geometryRecords.ReadTopologyEdgeUse(id, MaxEdgeDepth));
            return PointLines.TryGetValue(use.EdgeId, out var edge) ? new(edge, !use.IsForward) : reader.ReadEdgeUse(id);
        }

        internal void CollapseSliverAdjacencies(IEnumerable<StepFaceBounds> boundaries, Dictionary<int, int> merged,
            IReadOnlyList<SliverSidePair> pairs)
        {
            foreach (var (from, to) in merged)
            {
                var source = _vertices[from];
                var target = _vertices[to];
                var required = Read(source.Point).OffsetFrom(Read(target.Point)).Length + source.Tolerance;
                _vertices[to] = target with { Tolerance = Math.Max(target.Tolerance, required) };
            }
            for (var i = 0; i < Edges.Count; i++)
            {
                var edge = Edges[i];
                var first = edge.StartVertex!.Value;
                var last = edge.EndVertex!.Value;
                Edges[i] = edge with
                {
                    StartVertex = merged.GetValueOrDefault(first, first),
                    EndVertex = merged.GetValueOrDefault(last, last),
                };
            }
            foreach (var id in _vertexIndices.Keys.ToArray())
            {
                var index = _vertexIndices[id];
                _vertexIndices[id] = merged.GetValueOrDefault(index, index);
            }

            var twins = new Dictionary<int, (int Edge, bool Reverse)>();
            foreach (var sides in pairs)
            {
                var retained = Edges[sides.Keep];
                Edges[sides.Keep] = retained with { Tolerance = Math.Max(retained.Tolerance, Edges[sides.Drop].Tolerance + sides.Distance) };
                twins.Add(sides.Drop, (sides.Keep, sides.Reverse));
            }
            var bounds = boundaries.ToArray();
            var loops = bounds.SelectMany(bound => bound.Edges).ToArray();
            var counts = new int[Edges.Count];
            foreach (var loop in loops)
                foreach (var use in loop)
                    counts[use.Edge]++;
            CompactEdges(loops, counts, twins);
            CompactVertices(bounds.SelectMany(bound => bound.Vertices));
        }
    }
}
