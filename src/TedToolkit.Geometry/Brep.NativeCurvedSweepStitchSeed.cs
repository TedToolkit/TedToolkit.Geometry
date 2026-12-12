// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep/topology_sweep/engine.rs::{sweep_whole,sweep_edge_high,move_back_faces}.

using static TedToolkit.Geometry.BrepStitcher;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record NativeCurvedSweepStitchSeed(Brep Assembly, SweepBoundaryWalk Boundary, SweepShellWalk Shells,
        SweepJoinChoices Choices, BrepFaceId[] FaceOrder, BrepVertexId[] Vertices, BrepVertex[] VertexDefinitions, bool[] CarrierForward,
        Dictionary<int, BrepEdgeUseReference> Coedges);

    private NativeCurvedSweepStitchSeed? ReadNativeCurvedSweepStitchSeed(BrepEdgeId[] outline, BoxSweepFaceCopies front,
        BoxSweepFaceCopies back, IReadOnlyList<BrepTranslatedEdgeSheet> walls, Vector3d direction,
        CancellationToken cancellationToken)
    {
        // The single regular lamina and its two imprinted patches remain on both caps.
        if (_faces.Length != 2 || front.Body._faces.Length != _faces.Length || back.Body._faces.Length != _faces.Length ||
            _faces.Any(face => face.FirstSideIsReversed || face.Plane is not null) ||
            _edges.Any(edge => edge.RayTraversalIsReversed || !edge.StartVertex.HasValue || !edge.EndVertex.HasValue) ||
            outline.Length != _edges.Length || walls.Count != outline.Length)
            return null;

        var faceEdges = _faces.Select(face => face.Loops.ToArray()
            .SelectMany(loop => GetLoop(loop).Edges.ToArray()).Select(use => use.Edge).ToArray()).ToArray();
        var primary = new SweepPrimaryUse[_edges.Length];
        var incident = new BrepFaceId[_edges.Length][];
        var assigned = new bool[_edges.Length];
        for (var fi = 0; fi < faceEdges.Length; fi++)
        foreach (var id in faceEdges[fi])
        {
            if (assigned[id.Index])
                continue;
            var face = new BrepFaceId(fi);
            var uses = GetRadialEdgeUses(id);
            if (uses.Length is < 1 or > 2)
                return null;
            var entry = uses[uses[0].Face == face ? 0 : 1];
            primary[id.Index] = new(entry, new(face, entry.IsUpper != GetEdge(id).RayTraversalIsReversed));
            incident[id.Index] = uses.Length == 1 ? [face] : [face, uses[uses[0].Face == face ? 1 : 0].Face];
            assigned[id.Index] = true;
        }
        if (!TryReadSweepBackOrder(outline, primary, faceEdges, incident, direction, out var backs, cancellationToken) ||
            backs.Length != _faces.Length)
            return null;

        Brep[] pieces = [front.Body, back.Body, .. walls.Select(wall => wall.Sheet)];
        var assembly = Compose(pieces);
        var faceOffsets = new int[pieces.Length];
        var edgeOffsets = new int[pieces.Length];
        var vertexOffsets = new int[pieces.Length];
        for (var i = 1; i < pieces.Length; i++)
        {
            var previous = pieces[i - 1];
            faceOffsets[i] = faceOffsets[i - 1] + previous._faces.Length;
            edgeOffsets[i] = edgeOffsets[i - 1] + previous._edges.Length;
            vertexOffsets[i] = vertexOffsets[i - 1] + previous._vertices.Length;
        }

        var shells = new SweepShellWalk(new(0));
        var boundary = new SweepBoundaryWalk(shells);
        var choices = new SweepJoinChoices();
        var vertices = new List<BrepVertexId>(assembly._vertices.Length);
        var usedVertices = new HashSet<BrepVertexId>();
        var usedEdges = new HashSet<BrepEdgeId>();
        var carrierForward = new bool[assembly._edges.Length];
        var faceOrder = new List<BrepFaceId>(assembly._faces.Length);
        var coedges = new Dictionary<int, BrepEdgeUseReference>();
        var shell = 0;

        var frontIds = Enumerable.Range(0, _faces.Length).Select(index => new BrepFaceId(index)).ToArray();
        AddShell(0, frontIds, nativeReversed: false);
        for (var i = 0; i < front.Body._vertices.Length; i++)
            AddVertex(new(i));
        foreach (var (source, id) in front.Edges)
            carrierForward[id.Index] = !GetEdge(source).RayTraversalIsReversed;
        for (var i = 0; i < front.Body._edges.Length; i++)
            AddEdge(new(i));
        var discovered = new HashSet<BrepEdgeId>();
        foreach (var face in frontIds)
            AddCapUses(front, 0, face, discovered);

        for (var i = 0; i < walls.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sourceId = outline[i];
            var sourceEdge = GetEdge(sourceId);
            var reversed = sourceEdge.RayTraversalIsReversed;
            var piece = i + 2;
            var wall = walls[i];
            if (wall.EndRail is null || sourceEdge.StartVertex is null || sourceEdge.EndVertex is null)
                return null;
            var profile = ReadBoxSweepWallSeed(wall, reversed);
            AddShell(piece, [new(0)], reversed);
            var side = new BrepFaceUse(new(faceOffsets[piece]), reversed);
            foreach (var vertex in profile.Vertices)
                AddVertex(PlacedVertex(piece, vertex));
            foreach (var edge in profile.Edges)
            {
                var placed = PlacedEdge(piece, edge.Edge);
                var first = PlacedVertex(piece, edge.SameSideStart);
                carrierForward[placed.Index] = (assembly.GetEdge(placed).StartVertex == first) == edge.SameSideIncreasing;
                AddEdge(placed);
                AddFacePair(placed, side, first,
                    PlacedVertex(piece, edge.OppositeSideStart), edge.SameSideIncreasing, preferPrimarySame: false);
            }

            var origin = new SweepEntityIdentity(front.Edges[sourceId]);
            choices.MarkSame(origin, new(PlacedEdge(piece, wall.TranslatedBoundary)));
            choices.MarkHigher(origin, new(side.Face));
            var low = (reversed ? sourceEdge.EndVertex : sourceEdge.StartVertex)!.Value;
            var high = (reversed ? sourceEdge.StartVertex : sourceEdge.EndVertex)!.Value;
            var lowSource = new SweepEntityIdentity(front.Vertices[low]);
            var highSource = new SweepEntityIdentity(front.Vertices[high]);
            choices.MarkSame(lowSource, new(PlacedVertex(piece, profile.Vertices[2])));
            choices.MarkSame(highSource, new(PlacedVertex(piece, profile.Vertices[3])));
            choices.MarkHigher(lowSource, new(PlacedEdge(piece, profile.Edges[1].Edge)));
            choices.MarkHigher(highSource, new(PlacedEdge(piece, profile.Edges[3].Edge)));
        }

        AddShell(1, backs, nativeReversed: false);
        foreach (var face in backs)
        {
            foreach (var trim in ReadFaceTrims(face))
            {
                var old = GetEdge(trim.Edge!.Value);
                var start = (trim.IsReversed ? old.EndVertex : old.StartVertex)!.Value;
                AddVertex(PlacedVertex(1, back.Vertices[start]));
                var placed = PlacedEdge(1, back.Edges[trim.Edge.Value]);
                carrierForward[placed.Index] = !old.RayTraversalIsReversed;
                AddEdge(placed);
            }
        }
        discovered.Clear();
        foreach (var face in backs)
            AddCapUses(back, 1, face, discovered);
        if (usedVertices.Count != assembly._vertices.Length || usedEdges.Count != assembly._edges.Length)
            return null;

        var definitions = assembly._vertices.ToArray();
        var survivors = vertices.ToHashSet();
        GlueSweepVerticesInSourceOrder([.. vertices], id => definitions[id.Index], Tolerance, (first, second, distance) =>
        {
            var keepFirst = choices.KeepFirst(new(first), new(second));
            var (keep, remove) = keepFirst ? (first, second) : (second, first);
            boundary.GlueVertices(keep, remove);
            survivors.Remove(remove);
            var vertex = definitions[keep.Index];
            definitions[keep.Index] = vertex with
            {
                Tolerance = Math.Max(vertex.Tolerance, distance + definitions[remove.Index].Tolerance),
            };
            return keepFirst ? SweepGlueResult.KeptFirst : SweepGlueResult.KeptSecond;
        }, cancellationToken);

        return new(assembly, boundary, shells, choices, [.. faceOrder], [.. vertices.Where(survivors.Contains)], definitions, carrierForward, coedges);

        IEnumerable<BrepTrim> ReadFaceTrims(BrepFaceId face) => GetFace(face).Loops.ToArray()
            .Select(GetLoop).SelectMany(loop => Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim));

        void AddCapUses(BoxSweepFaceCopies copy, int piece, BrepFaceId face, HashSet<BrepEdgeId> discovered)
        {
            var side = new BrepFaceUse(new(faceOffsets[piece] + face.Index), false);
            var trims = ReadFaceTrims(face).ToArray();
            var newWires = trims.Where(trim => discovered.Add(trim.Edge!.Value)).ToArray();
            foreach (var trim in newWires.Concat(trims.Except(newWires)))
            {
                var id = trim.Edge!.Value;
                var source = GetEdge(id);
                var first = (trim.IsReversed ? source.EndVertex : source.StartVertex)!.Value;
                var second = (trim.IsReversed ? source.StartVertex : source.EndVertex)!.Value;
                var from = PlacedVertex(piece, copy.Vertices[first]);
                var to = PlacedVertex(piece, copy.Vertices[second]);
                var edge = PlacedEdge(piece, copy.Edges[id]);
                AddFacePair(edge, side, from, to, trim.IsReversed == source.RayTraversalIsReversed, preferPrimarySame: true);
            }
        }

        void AddShell(int piece, ReadOnlySpan<BrepFaceId> faces, bool nativeReversed)
        {
            var members = new BrepFaceUse[2 * faces.Length];
            for (var i = 0; i < faces.Length; i++)
            {
                var id = new BrepFaceId(faceOffsets[piece] + faces[i].Index);
                faceOrder.Add(id);
                members[2 * i] = new(id, nativeReversed);
                members[2 * i + 1] = new(id, !nativeReversed);
            }
            shells.Add(new(shell++), new(0), members);
        }

        void AddFacePair(BrepEdgeId edge, BrepFaceUse side, BrepVertexId from, BrepVertexId to, bool increasing, bool preferPrimarySame)
        {
            var mate = side with { IsReversed = !side.IsReversed };
            var (first, second) = boundary.AddFacePair(edge, (from, side, increasing), (to, mate, !increasing), preferPrimarySame);
            var use = assembly.GetRadialEdgeUses(edge).ToArray().Single(occurrence => occurrence.Face == side.Face);
            coedges.Add(first, use);
            coedges.Add(second, use);
        }

        void AddVertex(BrepVertexId vertex)
        {
            if (usedVertices.Add(vertex))
            {
                vertices.Add(vertex);
                boundary.AddVertex(vertex);
            }
        }

        void AddEdge(BrepEdgeId edge)
        {
            if (usedEdges.Add(edge))
                boundary.AddEdge(edge);
        }

        BrepVertexId PlacedVertex(int piece, BrepVertexId vertex) => new(vertexOffsets[piece] + vertex.Index);
        BrepEdgeId PlacedEdge(int piece, BrepEdgeId edge) => new(edgeOffsets[piece] + edge.Index);
    }
}
