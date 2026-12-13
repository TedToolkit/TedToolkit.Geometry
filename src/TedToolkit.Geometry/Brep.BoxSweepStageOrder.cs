// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using static TedToolkit.Geometry.BrepStitcher;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record BoxSweepStageOrder(BrepFaceId[] Faces, bool[] InitialChartReversed, ImmutableArray<BrepFaceUse> ShellMembers,
        Brep SplitBody, SweepBoundaryWalk Boundary, BrepVertexId[] LiveVertices);

    private sealed record BoxSweepFaceCopies(Brep Body, Dictionary<BrepEdgeId, BrepEdgeId> Edges,
        Dictionary<BrepVertexId, BrepVertexId> Vertices);

    private BoxSweepStageOrder? ReadBoxSweepStageOrder(BrepEdgeId[] outline, BoxSweepFaceCopies front, BoxSweepFaceCopies back,
        IReadOnlyList<BrepTranslatedEdgeSheet> walls, bool[] frontMask, bool[] backMask, Vector3d direction,
        CancellationToken cancellationToken, Action<string>? rejected = null)
    {
        if (front.Body._faces.Length != 4 || back.Body._faces.Length != 2 || back.Body._vertices.Length != 8 ||
            front.Body._vertices.Length != 8)
            return Reject($"Copied groups have {front.Body._faces.Length}/{front.Body._vertices.Length} front faces/vertices and " +
                $"{back.Body._faces.Length}/{back.Body._vertices.Length} back faces/vertices.");
        if (ReadBoxSweepSourceSeed() is not { } source)
            return Reject("The scene has no held box seed.");
        if (!TryReadHeldSweepSilhouettes(outline, out var orderedWalls))
            return Reject("The silhouette has missing or duplicate held ranks.");

        var primary = new SweepPrimaryUse[_edges.Length];
        var incidentFaces = new BrepFaceId[_edges.Length][];
        var faceEdges = source.FaceTrims.Select(trims => trims.Select(use =>
            GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).Edge!.Value).ToArray()).ToArray();
        var scenePrimary = new Dictionary<BrepEdgeId, BrepFaceId>();
        for (var fi = 0; fi < faceEdges.Length; fi++)
            foreach (var edge in faceEdges[fi])
                scenePrimary.TryAdd(edge, new(fi));
        foreach (var edge in source.Edges)
        {
            var uses = GetRadialEdgeUses(edge);
            if (uses.Length != 2)
                return Reject($"Held source edge {edge.Index} has {uses.Length} radial occurrences.");
            // sweep_whole copies the HCR faces into the working body before looking up
            // the primary edge use. The copy allocates the first face's pair, while the
            // held primitive pair belongs to the box before scene copying.
            var anchor = uses[0].Face == scenePrimary[edge] ? 0 : 1;
            var first = uses[anchor];
            var copiedIncreasing = !GetEdge(edge).RayTraversalIsReversed;
            primary[edge.Index] = new(first, new(first.Face, first.IsUpper == copiedIncreasing));
            incidentFaces[edge.Index] = [first.Face, uses[1 - anchor].Face];
        }
        if (!TryReadSweepBackOrder(orderedWalls, primary, faceEdges, incidentFaces, direction, out var backs, cancellationToken))
            return Reject("The held primary edge use did not select each translated component.");
        if (!backs.ToHashSet().SetEquals(Enumerable.Range(0, backMask.Length).Where(i => backMask[i]).Select(i => new BrepFaceId(i))))
            return Reject($"The held traversal returned faces [{string.Join(",", backs.Select(face => face.Index))}] rather than " +
                $"[{string.Join(",", Enumerable.Range(0, backMask.Length).Where(i => backMask[i]))}].");

        Brep[] pieces = [front.Body, back.Body, .. walls.Select(wall => wall.Sheet)];
        var assembly = Compose(pieces);
        var shell = new SweepShellWalk(new(0));
        var boundary = new SweepBoundaryWalk(shell);
        var map = new SweepJoinChoices();
        var faceOrder = new List<BrepFaceId>(assembly._faces.Length);
        var vertexOrder = new List<BrepVertexId>(assembly._vertices.Length);
        var edgeOrder = new List<BrepEdgeId>(assembly._edges.Length);
        var increasing = new bool[assembly._edges.Length];
        var carrierForward = new bool[assembly._edges.Length];
        var reversedCharts = new bool[assembly._faces.Length];
        var backIds = Enumerable.Range(0, backMask.Length).Where(i => backMask[i]).Select(i => new BrepFaceId(i)).ToArray();
        var groups = 0;
        var faceOffsets = new int[pieces.Length];
        var edgeOffsets = new int[pieces.Length];
        var vertexOffsets = new int[pieces.Length];
        for (var i = 1; i < pieces.Length; i++)
        {
            faceOffsets[i] = faceOffsets[i - 1] + pieces[i - 1]._faces.Length;
            edgeOffsets[i] = edgeOffsets[i - 1] + pieces[i - 1]._edges.Length;
            vertexOffsets[i] = vertexOffsets[i - 1] + pieces[i - 1]._vertices.Length;
        }

        // The retained source shell keeps its forward Same list and reversed mate list.
        var frontSame = Enumerable.Range(0, frontMask.Count(keep => keep)).Select(i => new BrepFaceUse(new(i), false)).ToArray();
        shell.Add(new(groups++), new(0), [.. frontSame, .. frontSame.Reverse().Select(side => side with { IsReversed = true })]);
        faceOrder.AddRange(frontSame.Select(side => side.Face));
        foreach (var vertex in source.Vertices)
            if (front.Vertices.TryGetValue(vertex, out var moved))
                AddVertex(moved);
        foreach (var edge in source.Edges)
            if (front.Edges.TryGetValue(edge, out var moved))
            {
                var forward = !GetEdge(edge).RayTraversalIsReversed;
                AddEdge(moved, forward, forward);
            }

        var discoveredEdges = new HashSet<BrepEdgeId>();
        var frontOrdinal = 0;
        for (var fi = 0; fi < source.FaceTrims.Length; fi++)
        {
            // MakeFace allocates the wires in a first scan, then adds uses to previously
            // allocated edges. Before boxes lose the moving faces, their initial scan still
            // controls which edges are already present on the next retained face.
            var trims = source.FaceTrims[fi].Select(ReadTrim).ToArray();
            var wires = trims.Where(trim => discoveredEdges.Add(trim.Edge!.Value)).ToArray();
            if (!frontMask[fi])
                continue;
            var side = frontSame[frontOrdinal++];
            foreach (var trim in wires.Concat(trims.Except(wires)))
                AddSourceTrim(trim, side, front, 0);
        }

        foreach (var id in orderedWalls)
        {
            var at = Array.IndexOf(outline, id);
            var piece = at + 2;
            var wall = walls[at];
            var sourceEdge = GetEdge(id);
            var reversed = sourceEdge.RayTraversalIsReversed;
            var profile = ReadBoxSweepWallSeed(wall, reversed);
            var side = new BrepFaceUse(new(faceOffsets[piece]), reversed);
            reversedCharts[side.Face.Index] = reversed;
            shell.Add(new(groups++), new(0), [side, side with { IsReversed = !side.IsReversed }]);
            faceOrder.Add(side.Face);
            foreach (var vertex in profile.Vertices)
                AddVertex(PlacedVertex(piece, vertex));
            foreach (var edge in profile.Edges)
            {
                var placed = PlacedEdge(piece, edge.Edge);
                var first = PlacedVertex(piece, edge.SameSideStart);
                var second = PlacedVertex(piece, edge.OppositeSideStart);
                var primaryIncreasing = assembly.GetEdge(placed).StartVertex == first;
                AddEdge(placed, primaryIncreasing, primaryIncreasing == edge.SameSideIncreasing);
                boundary.AddFacePair(placed, (first, side, edge.SameSideIncreasing),
                    (second, side with { IsReversed = !side.IsReversed }, !edge.SameSideIncreasing));
            }

            var original = new SweepEntityIdentity(front.Edges[id]);
            map.MarkSame(original, new(PlacedEdge(piece, wall.TranslatedBoundary)));
            map.MarkHigher(original, new(side.Face));
            var low = (reversed ? sourceEdge.EndVertex : sourceEdge.StartVertex)!.Value;
            var high = (reversed ? sourceEdge.StartVertex : sourceEdge.EndVertex)!.Value;
            var lowSource = new SweepEntityIdentity(front.Vertices[low]);
            var highSource = new SweepEntityIdentity(front.Vertices[high]);
            map.MarkSame(lowSource, new(PlacedVertex(piece, profile.Vertices[2])));
            map.MarkSame(highSource, new(PlacedVertex(piece, profile.Vertices[3])));
            map.MarkHigher(lowSource, new(PlacedEdge(piece, profile.Edges[1].Edge)));
            map.MarkHigher(highSource, new(PlacedEdge(piece, profile.Edges[3].Edge)));
        }

        foreach (var original in backs)
        {
            var face = new BrepFaceId(faceOffsets[1] + Array.IndexOf(backIds, original));
            var side = new BrepFaceUse(face, false);
            shell.Add(new(groups++), new(0), [side, side with { IsReversed = true }]);
            faceOrder.Add(face);
            foreach (var occurrence in source.FaceTrims[original.Index])
            {
                var trim = ReadTrim(occurrence);
                var id = trim.Edge!.Value;
                var old = GetEdge(id);
                var start = (trim.IsReversed ? old.EndVertex : old.StartVertex)!.Value;
                AddVertex(PlacedVertex(1, back.Vertices[start]));
                var forward = !old.RayTraversalIsReversed;
                AddEdge(PlacedEdge(1, back.Edges[id]), forward, forward);
            }
            foreach (var occurrence in source.FaceTrims[original.Index])
                AddSourceTrim(ReadTrim(occurrence), side, back, 1);
        }
        if (vertexOrder.Count != assembly._vertices.Length || edgeOrder.Count != assembly._edges.Length)
            return Reject($"The source built {vertexOrder.Count} vertices and {edgeOrder.Count} edges for " +
                $"{assembly._vertices.Length} vertices and {assembly._edges.Length} edges.");

        var splits = new List<SweepBoundarySplit>();
        var splitBody = SplitPlanarSweepVertices(assembly, [.. vertexOrder], [.. edgeOrder], id => increasing[id.Index],
            splits, Tolerance, cancellationToken);
        var sourceIdentities = Enumerable.Range(0, splitBody._edges.Length).ToArray();
        Array.Resize(ref carrierForward, splitBody._edges.Length);
        var nextSource = assembly._edges.Length;
        foreach (var split in splits)
        {
            boundary.SplitEdge(split);
            vertexOrder.Add(split.NewVertex);
            sourceIdentities[split.Kept.Index] = sourceIdentities[split.Previous.Index];
            sourceIdentities[split.Created.Index] = nextSource++;
            carrierForward[split.Kept.Index] = carrierForward[split.Previous.Index];
            carrierForward[split.Created.Index] = carrierForward[split.Previous.Index];
        }
        var bumped = splitBody.Vertices.ToArray();
        var liveVertices = vertexOrder.ToHashSet();
        GlueSweepVerticesInSourceOrder([.. vertexOrder], id => bumped[id.Index], Tolerance, (a, b, gap) =>
        {
            var first = map.KeepFirst(new(a), new(b));
            var (keep, remove) = first ? (a, b) : (b, a);
            boundary.GlueVertices(keep, remove);
            liveVertices.Remove(remove);
            var tolerance = Math.Max(bumped[keep.Index].Tolerance, gap + bumped[remove.Index].Tolerance);
            bumped[keep.Index] = bumped[keep.Index] with { Tolerance = tolerance };
            return first ? SweepGlueResult.KeptFirst : SweepGlueResult.KeptSecond;
        }, cancellationToken);

        var retainedVertices = vertexOrder.Where(liveVertices.Contains).ToArray();
        GlueBoxSweepEdges(splitBody, boundary, map, retainedVertices, sourceIdentities, carrierForward, Tolerance, cancellationToken);
        var exterior = shell.ReadExteriorShells();
        return exterior is [var sameShell] ? new([.. faceOrder], reversedCharts, shell.ReadMembers(sameShell),
            splitBody, boundary, retainedVertices) : Reject($"The source left {exterior.Length} exterior shells after edge glue.");

        BoxSweepStageOrder? Reject(string reason)
        {
            rejected?.Invoke(reason);
            return null;
        }

        BrepTrim ReadTrim(BrepEdgeUseReference use) => GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

        void AddSourceTrim(BrepTrim trim, BrepFaceUse side, BoxSweepFaceCopies copy, int piece)
        {
            var edgeId = trim.Edge!.Value;
            var edge = GetEdge(edgeId);
            var start = PlacedVertex(piece, copy.Vertices[(trim.IsReversed ? edge.EndVertex : edge.StartVertex)!.Value]);
            var end = PlacedVertex(piece, copy.Vertices[(trim.IsReversed ? edge.StartVertex : edge.EndVertex)!.Value]);
            var same = trim.IsReversed == edge.RayTraversalIsReversed;
            boundary.AddFacePair(PlacedEdge(piece, copy.Edges[edgeId]), (start, side, same),
                (end, side with { IsReversed = !side.IsReversed }, !same), preferPrimarySame: true);
        }

        void AddVertex(BrepVertexId vertex)
        {
            boundary.AddVertex(vertex);
            vertexOrder.Add(vertex);
        }

        void AddEdge(BrepEdgeId edge, bool primaryIncreasing, bool forward)
        {
            boundary.AddEdge(edge);
            edgeOrder.Add(edge);
            increasing[edge.Index] = primaryIncreasing;
            carrierForward[edge.Index] = forward;
        }

        BrepVertexId PlacedVertex(int piece, BrepVertexId id) => new(vertexOffsets[piece] + id.Index);
        BrepEdgeId PlacedEdge(int piece, BrepEdgeId id) => new(edgeOffsets[piece] + id.Index);
    }
}
