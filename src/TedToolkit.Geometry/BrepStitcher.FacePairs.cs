// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SmStitch::DoSimpleFaceStitch in USD BRep v1.0.2.
// Named boundary failures follow solidcore/src/error/heal.rs and heal/stitch/p1.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies the two boundaries for a face-pair stitch.</summary>
/// <param name="RetainedFace">The face to retain.</param>
/// <param name="RemovedFace">The matching face to remove when face removal is enabled.</param>
public readonly record struct BrepFaceStitchPair(BrepFaceId RetainedFace, BrepFaceId RemovedFace);

/// <summary>A boundary incompatibility found while preparing a face-pair stitch.</summary>
public abstract record BrepFaceStitchFailure
{
    private BrepFaceStitchFailure() { }

    /// <summary>The lists of retained and removed faces are empty or of different lengths.</summary>
    public sealed record FaceListsDiffer : BrepFaceStitchFailure;

    /// <summary>The boundary vertices or edges have incompatible counts or connectivity.</summary>
    public sealed record FacesDoNotMatch : BrepFaceStitchFailure;

    /// <summary>At least one retained boundary vertex has no counterpart within the stitch tolerance.</summary>
    /// <param name="Distance">The largest distance from an unmatched vertex to its nearest counterpart.</param>
    /// <param name="Tolerance">The strict vertex matching tolerance.</param>
    public sealed record VerticesApart(double Distance, double Tolerance) : BrepFaceStitchFailure;

    /// <summary>Matched topological edges have spatial curves outside the endpoint or interior tolerance.</summary>
    /// <param name="Distance">The measured endpoint mismatch or sampled curve distance.</param>
    /// <param name="Tolerance">The threshold used by the failing check.</param>
    public sealed record EdgesApart(double Distance, double Tolerance) : BrepFaceStitchFailure;
}

/// <summary>Reports compatibility, measured boundary gaps, and the resulting topology.</summary>
/// <param name="Body">The resulting snapshot, or the assembled input when no topology changes.</param>
/// <param name="IsCompatible">Whether the boundaries passed all checks and the requested topology changes succeeded.</param>
/// <param name="MaximumVertexGap">The largest gap among the vertex matches found.</param>
/// <param name="MaximumEdgeGap">The largest sampled edge gap among the edge matches accepted.</param>
public sealed record BrepFacePairStitchResult(Brep Body, bool IsCompatible, double MaximumVertexGap, double MaximumEdgeGap)
{
    /// <summary>Gets the failed boundary check, or null when boundary matching succeeded.</summary>
    public BrepFaceStitchFailure? BoundaryFailure { get; init; }

    /// <summary>Gets the number of edge joins. The pinned face-pair routine performs zero edge joins.</summary>
    public int StitchedEdgeCount => 0;
}

public static partial class BrepStitcher
{
    /// <summary>Checks pairs of face boundaries, optionally removes the paired faces, and joins eligible lamina vertices.</summary>
    /// <param name="source">The input snapshot.</param>
    /// <param name="pairs">The ordered face ID pairs in the snapshot.</param>
    /// <param name="tolerance">The positive finite model-space distance limit for boundary matching.</param>
    /// <param name="removePairedFaces">Whether to remove the paired faces before joining eligible vertices.</param>
    /// <returns>Compatibility, diagnostics, and the resulting snapshot.</returns>
    /// <exception cref="ArgumentNullException">The snapshot is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or a face ID is invalid.</exception>
    /// <exception cref="ArgumentException">Face removal names a face to keep and remove or removes the same face twice.</exception>
    public static BrepFacePairStitchResult StitchFacePairs(Brep source, ReadOnlySpan<BrepFaceStitchPair> pairs,
        double tolerance, bool removePairedFaces = false)
    {
        ArgumentNullException.ThrowIfNull(source);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var removed = new HashSet<BrepFaceId>();
        foreach (var pair in pairs)
        {
            if ((uint)pair.RetainedFace.Index >= source.Faces.Length || (uint)pair.RemovedFace.Index >= source.Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(pairs));
            if (!removed.Add(pair.RemovedFace) && removePairedFaces)
                throw new ArgumentException("Each removed face must occur once.", nameof(pairs));
        }
        if (removePairedFaces)
            foreach (var pair in pairs)
                if (removed.Contains(pair.RetainedFace))
                    throw new ArgumentException("A retained face also appears among the removed faces.", nameof(pairs));

        var matches = new List<(BrepVertexId Retained, BrepVertexId Removed)>();
        var vertexPairs = new Dictionary<BrepVertexId, BrepVertexId>();
        var vertexGap = 0d;
        var edgeGap = 0d;
        if (pairs.IsEmpty)
            return Incompatible(new BrepFaceStitchFailure.FaceListsDiffer());
        foreach (var pair in pairs)
        {
            var first = FaceBoundary(source, pair.RetainedFace);
            var second = FaceBoundary(source, pair.RemovedFace);
            if (first.Vertices.Length != second.Vertices.Length)
                return Incompatible(new BrepFaceStitchFailure.FacesDoNotMatch());

            var largestUnpairedGap = 0d;
            foreach (var a in first.Vertices)
            {
                var nearest = double.PositiveInfinity;
                foreach (var b in second.Vertices)
                {
                    var distance = source.GetVertex(a).Point.OffsetFrom(source.GetVertex(b).Point).Length;
                    nearest = Math.Min(nearest, distance);
                    if (distance >= tolerance)
                        continue;
                    matches.Add((a, b));
                    vertexPairs.TryAdd(a, b);
                    vertexGap = Math.Max(vertexGap, distance);
                    break;
                }
                if (nearest >= tolerance)
                    largestUnpairedGap = Math.Max(largestUnpairedGap, nearest);
            }
            if (largestUnpairedGap >= tolerance)
                return Incompatible(new BrepFaceStitchFailure.VerticesApart(largestUnpairedGap, tolerance));
            if (first.Edges.Length != second.Edges.Length || first.Edges.Length != first.Vertices.Length)
                return Incompatible(new BrepFaceStitchFailure.FacesDoNotMatch());

            foreach (var id in first.Edges)
            {
                var edge = source.GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                    !vertexPairs.TryGetValue(start, out var otherStart) || !vertexPairs.TryGetValue(end, out var otherEnd))
                    return Incompatible(new BrepFaceStitchFailure.FacesDoNotMatch());
                var matched = false;
                foreach (var candidateId in second.Edges)
                {
                    var candidate = source.GetEdge(candidateId);
                    if ((candidate.StartVertex, candidate.EndVertex) != (otherStart, otherEnd) &&
                        (candidate.StartVertex, candidate.EndVertex) != (otherEnd, otherStart))
                        continue;
                    if (MeasureFacePairEdge(edge, candidate, tolerance, out var gap) is { } failure)
                        return Incompatible(failure);
                    edgeGap = Math.Max(edgeGap, gap);
                    matched = true;
                    break;
                }
                if (!matched)
                    return Incompatible(new BrepFaceStitchFailure.FacesDoNotMatch());
            }
        }

        if (!removePairedFaces)
            removed.Clear();
        var edited = ApplyFacePairEdits(source, removed, matches, tolerance);
        return new(edited ?? source, edited is not null, vertexGap, edgeGap);

        BrepFacePairStitchResult Incompatible(BrepFaceStitchFailure failure) =>
            new(source, false, vertexGap, edgeGap) { BoundaryFailure = failure };
    }

    /// <summary>Checks corresponding faces in two ordered lists and optionally stitches their boundaries after face removal.</summary>
    /// <returns>The stitch result, including a boundary failure when the lists are empty or differ in length.</returns>
    public static BrepFacePairStitchResult StitchFacePairs(Brep source, ReadOnlySpan<BrepFaceId> retainedFaces,
        ReadOnlySpan<BrepFaceId> removedFaces, double tolerance, bool removePairedFaces = false)
    {
        if (retainedFaces.Length != removedFaces.Length)
            return StitchFacePairs(source, ReadOnlySpan<BrepFaceStitchPair>.Empty, tolerance, removePairedFaces);
        var pairs = new BrepFaceStitchPair[retainedFaces.Length];
        for (var i = 0; i < pairs.Length; i++)
            pairs[i] = new(retainedFaces[i], removedFaces[i]);
        return StitchFacePairs(source, pairs, tolerance, removePairedFaces);
    }

    /// <summary>Assembles snapshots in input order before stitching selected face pairs.</summary>
    /// <param name="sources">The snapshots to assemble.</param>
    /// <param name="pairs">Face pairs using face indices in the concatenated snapshots.</param>
    /// <param name="tolerance">The positive finite model-space distance limit for boundary matching.</param>
    /// <param name="removePairedFaces">Whether to remove the paired faces before joining eligible vertices.</param>
    /// <returns>Compatibility, diagnostics, and the resulting snapshot.</returns>
    public static BrepFacePairStitchResult StitchFacePairs(ReadOnlySpan<Brep> sources, ReadOnlySpan<BrepFaceStitchPair> pairs,
        double tolerance, bool removePairedFaces = false) =>
        StitchFacePairs(Compose(sources), pairs, tolerance, removePairedFaces);

    private static (BrepVertexId[] Vertices, BrepEdgeId[] Edges) FaceBoundary(Brep body, BrepFaceId face)
    {
        var vertices = new List<BrepVertexId>();
        var edges = new List<BrepEdgeId>();
        foreach (var id in body.GetFace(face).Loops)
        {
            var loop = body.GetLoop(id);
            if (loop.Vertex is { } point)
            {
                vertices.Add(point);
                continue;
            }
            var loopVertices = new HashSet<BrepVertexId>();
            var loopEdges = new HashSet<BrepEdgeId>();
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = loop.GetTrim(j);
                if (trim.Edge is { } edgeId)
                {
                    if (loopEdges.Add(edgeId))
                        edges.Add(edgeId);
                    var edge = body.GetEdge(edgeId);
                    var start = trim.IsReversed ? edge.EndVertex : edge.StartVertex;
                    if (start is { } vertex && loopVertices.Add(vertex))
                        vertices.Add(vertex);
                }
                else if (trim.SingularVertex is { } vertex && loopVertices.Add(vertex))
                    vertices.Add(vertex);
            }
        }
        return (vertices.ToArray(), edges.ToArray());
    }

    private static BrepFaceStitchFailure.EdgesApart? MeasureFacePairEdge(BrepEdge edge, BrepEdge other, double tolerance, out double gap)
    {
        gap = 0;
        var first = EdgePoint(edge, 0);
        var last = EdgePoint(edge, 1);
        var otherFirst = EdgePoint(other, 0);
        var otherLast = EdgePoint(other, 1);
        var forwardGap = Math.Max(first.OffsetFrom(otherFirst).Length, last.OffsetFrom(otherLast).Length);
        var reverse = forwardGap >= tolerance;
        if (reverse)
        {
            var reverseGap = Math.Max(first.OffsetFrom(otherLast).Length, last.OffsetFrom(otherFirst).Length);
            if (reverseGap >= tolerance)
                return new(Math.Min(forwardGap, reverseGap), tolerance);
        }

        var edgeTolerance = Math.Max(tolerance, edge.Tolerance + other.Tolerance);
        var samples = IsStraight(edge.Curve) && IsStraight(other.Curve) ? 2 : 10;
        for (var i = 0; i < samples; i++)
        {
            var fraction = (double)i / (samples - 1);
            var point = EdgePoint(other, reverse ? 1 - fraction : fraction);
            var distance = point.OffsetFrom(EdgePoint(edge, fraction)).Length;
            if (distance != 0 && Drop(edge, point, fraction) is { } projection)
                distance = Math.Min(distance, projection.Distance);
            if (distance > edgeTolerance)
                return new(distance, edgeTolerance);
            gap = Math.Max(gap, distance);
        }
        return null;
    }

    private static Brep? ApplyFacePairEdits(Brep source, HashSet<BrepFaceId> removed,
        List<(BrepVertexId Retained, BrepVertexId Removed)> matches, double tolerance)
    {
        var keep = Enumerable.Range(0, source.Faces.Length).Select(i => !removed.Contains(new(i))).ToArray();
        var incidences = new int[source.Edges.Length];
        for (var i = 0; i < keep.Length; i++)
            if (keep[i])
                foreach (var loop in source.Faces[i].Loops)
                    foreach (var use in source.GetLoop(loop).Edges)
                        incidences[use.Edge.Index]++;

        var wires = source.Shells.ToArray().SelectMany(shell => shell.WireEdges.ToArray()).ToHashSet();
        var incidentEdges = Enumerable.Range(0, source.Vertices.Length).Select(_ => new HashSet<int>()).ToArray();
        for (var i = 0; i < incidences.Length; i++)
        {
            if (incidences[i] == 0 && !wires.Contains(new(i)))
                continue;
            var edge = source.Edges[i];
            if (edge.StartVertex is { } a)
                incidentEdges[a.Index].Add(i);
            if (edge.EndVertex is { } b)
                incidentEdges[b.Index].Add(i);
        }

        var (shells, regions) = removed.Count == 0 ? (source.Shells.ToArray(), source.Regions.ToArray()) :
            OpenRegionsAtRemovedFaces(source, keep);
        var vertexRegions = regions.Length > 1 ? FacePairVertexRegions(source, shells) : null;
        var parents = Enumerable.Range(0, source.Vertices.Length).ToArray();
        var joined = new List<int>();
        foreach (var pair in matches)
        {
            var a = Find(parents, pair.Retained.Index);
            var b = Find(parents, pair.Removed.Index);
            if (a == b || !incidentEdges[a].Any(edge => incidences[edge] == 1) ||
                !incidentEdges[b].Any(edge => incidences[edge] == 1))
                continue;

            var gap = source.Vertices[a].Point.OffsetFrom(source.Vertices[b].Point).Length;
            if (gap > tolerance)
                return null;
            if (incidentEdges[a].Any(edge => incidentEdges[b].Contains(edge) && IsShortCommonEdge(source.Edges[edge], 2 * gap)))
                continue;
            if (vertexRegions is not null && !vertexRegions[a].Overlaps(vertexRegions[b]))
                return null;

            // The native callback keeps the vertex incident to more edges when the pair is within body tolerance.
            if (incidentEdges[b].Count > incidentEdges[a].Count)
                (a, b) = (b, a);
            incidentEdges[a].UnionWith(incidentEdges[b]);
            vertexRegions?[a].UnionWith(vertexRegions[b]);
            parents[b] = a;
            joined.Add(a);
        }

        if (joined.Count == 0 && removed.Count == 0)
            return source;

        var edges = source.Edges.ToArray();
        for (var i = 0; i < edges.Length; i++)
            edges[i] = edges[i] with { StartVertex = MapVertex(edges[i].StartVertex), EndVertex = MapVertex(edges[i].EndVertex) };

        var loops = source.Loops.ToArray();
        for (var i = 0; i < loops.Length; i++)
        {
            var input = loops[i];
            var trims = new BrepTrim[input.TrimCount];
            for (var j = 0; j < trims.Length; j++)
            {
                var trim = input.GetTrim(j);
                trims[j] = trim with { SingularVertex = MapVertex(trim.SingularVertex) };
            }
            loops[i] = new(trims, MapVertex(input.Vertex));
        }

        var opened = new Brep(source.Vertices.ToArray(), edges, loops, source.Faces.ToArray(), shells, regions,
            tolerance: source.Tolerance);
        var roots = joined.Select(vertex => new BrepVertexId(Find(parents, vertex))).ToHashSet();
        return KeepFaces(StitchState.MergeAdvancedShellContacts(opened, roots), keep);

        BrepVertexId? MapVertex(BrepVertexId? vertex) => vertex is { } id ? new(Find(parents, id.Index)) : null;
    }

    private static HashSet<BrepRegionId>[] FacePairVertexRegions(Brep body, BrepShell[] shells)
    {
        var regions = Enumerable.Range(0, body.Vertices.Length).Select(_ => new HashSet<BrepRegionId>()).ToArray();
        foreach (var shell in shells)
        {
            foreach (var id in shell.WireEdges)
                ConnectEdge(id, shell.Region);
            foreach (var side in shell.Faces)
                foreach (var loopId in body.GetFace(side.Face).Loops)
                {
                    var loop = body.GetLoop(loopId);
                    if (loop.Vertex is { } point)
                        regions[point.Index].Add(shell.Region);
                    for (var i = 0; i < loop.TrimCount; i++)
                    {
                        var trim = loop.GetTrim(i);
                        if (trim.Edge is { } edge)
                            ConnectEdge(edge, shell.Region);
                        else if (trim.SingularVertex is { } vertex)
                            regions[vertex.Index].Add(shell.Region);
                    }
                }
        }
        return regions;

        void ConnectEdge(BrepEdgeId id, BrepRegionId region)
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex is { } a)
                regions[a.Index].Add(region);
            if (edge.EndVertex is { } b)
                regions[b.Index].Add(region);
        }
    }

    private static bool IsShortCommonEdge(BrepEdge edge, double limit)
    {
        var length = 0d;
        var previous = EdgePoint(edge, 0);
        for (var i = 1; i <= 10 && length < limit; i++)
        {
            var point = EdgePoint(edge, i / 10d);
            length += point.OffsetFrom(previous).Length;
            previous = point;
        }
        return length < limit;
    }

    private static (BrepShell[] Shells, BrepRegion[] Regions) OpenRegionsAtRemovedFaces(Brep source, bool[] keep)
    {
        var regionParents = Enumerable.Range(0, source.Regions.Length).ToArray();
        var shellParents = Enumerable.Range(0, source.Shells.Length).ToArray();
        var affected = new Dictionary<BrepFaceId, int>();
        for (var i = 0; i < source.Shells.Length; i++)
            foreach (var side in source.Shells[i].Faces)
            {
                if (keep[side.Face.Index] || affected.TryAdd(side.Face, i))
                    continue;
                var a = Find(shellParents, affected[side.Face]);
                var b = Find(shellParents, i);
                shellParents[b] = a;
                var regionA = Find(regionParents, source.Shells[a].Region.Index);
                var regionB = Find(regionParents, source.Shells[b].Region.Index);
                if (source.Regions[regionB].IsExterior || !source.Regions[regionA].IsExterior && source.Regions[regionB].IsVoid)
                    (regionA, regionB) = (regionB, regionA);
                regionParents[regionB] = regionA;
            }

        var regionIds = Enumerable.Range(0, regionParents.Length).Where(i => regionParents[i] == i).ToArray();
        var regionIndices = regionIds.Select((old, index) => (old, index)).ToDictionary(item => item.old, item => item.index);
        var memberships = regionIds.Select(_ => new List<BrepShellId>()).ToArray();
        var shells = new List<BrepShell>();
        foreach (var group in Enumerable.Range(0, shellParents.Length).GroupBy(i => Find(shellParents, i)))
        {
            var faces = new List<BrepFaceUse>();
            var wires = new List<BrepEdgeId>();
            BrepVertexId? vertex = null;
            foreach (var id in group)
            {
                foreach (var side in source.Shells[id].Faces)
                    if (keep[side.Face.Index])
                        faces.Add(side);
                wires.AddRange(source.Shells[id].WireEdges);
                vertex ??= source.Shells[id].Vertex;
            }
            if (faces.Count == 0 && wires.Count == 0 && vertex is null)
                continue;
            var region = regionIndices[Find(regionParents, source.Shells[group.Key].Region.Index)];
            memberships[region].Add(new(shells.Count));
            shells.Add(new(new(region), faces.ToArray(), wires.ToArray(), vertex));
        }
        var regions = regionIds.Select((id, i) =>
            new BrepRegion(source.Regions[id].IsExterior, memberships[i].ToArray(), source.Regions[id].IsVoid)).ToArray();
        return (shells.ToArray(), regions);
    }

    private static int Find(int[] parents, int index)
    {
        while (parents[index] != index)
            index = parents[index];
        return index;
    }
}
