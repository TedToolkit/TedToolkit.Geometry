// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/tangent.rs and its blend::tangent_chain entry point.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>An ordered tangent-chain selection and the undecided edges it encountered.</summary>
/// <typeparam name="TMember">The topology identifier for an edge or a face.</typeparam>
/// <param name="Members">The distinct picks in input order, followed by members in discovery order.</param>
/// <param name="UndecidedEdges">The distinct undecided edges in discovery order.</param>
public readonly record struct BrepTangentChain<TMember>(ImmutableArray<TMember> Members, ImmutableArray<BrepEdgeId> UndecidedEdges);

public static partial class BrepOperations
{
    /// <summary>Finds the chain of crease edges that continue the picks tangentially at shared vertices.</summary>
    /// <param name="record">The portable topology whose indices identify the edges.</param>
    /// <param name="pickedEdges">At least one starting edge.</param>
    /// <param name="angleRadians">The shared turn and face smoothness tolerance, strictly between zero and π/2.</param>
    /// <param name="passedOver">Edges excluded from new members. An explicit pick is retained.</param>
    /// <param name="cancellationToken">A token that cancels the walk.</param>
    /// <returns>The tangent chain and undecided edges, using the record's indices.</returns>
    public static BrepTangentChain<BrepEdgeId> FindTangentEdgeChain(BrepRecord record, ReadOnlySpan<BrepEdgeId> pickedEdges,
        double angleRadians, ReadOnlySpan<BrepEdgeId> passedOver = default, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(record).FindTangentEdgeChain(pickedEdges, angleRadians, passedOver, cancellationToken);

    /// <summary>Finds the chain of crease edges that continue the picks tangentially at shared vertices.</summary>
    /// <param name="body">The B-rep snapshot supplying the geometry and the topology IDs.</param>
    /// <param name="pickedEdges">At least one starting edge.</param>
    /// <param name="angleRadians">The shared turn and face smoothness tolerance, strictly between zero and π/2.</param>
    /// <param name="passedOver">Edges excluded from new members. An explicit pick is retained.</param>
    /// <param name="cancellationToken">A token that cancels the walk.</param>
    /// <returns>The tangent chain and undecided edges, using the snapshot's indices.</returns>
    /// <remarks>Each edge is visited from its intrinsic start, then its end. Candidates at each vertex
    /// are visited in edge-index order. A candidate needs a turn strictly below the tolerance and a certified
    /// crease between two faces. Opposite known endpoint convexities stop the continuation.</remarks>
    /// <exception cref="ArgumentNullException">The snapshot is null.</exception>
    /// <exception cref="ArgumentException">The picks are empty.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle or a supplied edge ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">The walk was canceled.</exception>
    public static BrepTangentChain<BrepEdgeId> FindTangentEdgeChain(this Brep body, ReadOnlySpan<BrepEdgeId> pickedEdges,
        double angleRadians, ReadOnlySpan<BrepEdgeId> passedOver = default, CancellationToken cancellationToken = default)
    {
        ValidateTangentChain(body, angleRadians, cancellationToken);
        if (pickedEdges.IsEmpty)
            throw new ArgumentException("At least one starting edge is required.", nameof(pickedEdges));

        var edgeCount = body.Edges.Length;
        var visited = new bool[edgeCount];
        var skipped = new bool[edgeCount];
        var members = new List<BrepEdgeId>();
        foreach (var id in pickedEdges)
        {
            if ((uint)id.Index >= edgeCount)
                throw new ArgumentOutOfRangeException(nameof(pickedEdges));
            if (!visited[id.Index])
            {
                visited[id.Index] = true;
                members.Add(id);
            }
        }
        foreach (var id in passedOver)
        {
            if ((uint)id.Index >= edgeCount)
                throw new ArgumentOutOfRangeException(nameof(passedOver));
            skipped[id.Index] = true;
        }

        var adjacent = IndexVertexEdges(body, cancellationToken);
        var classifications = new Dictionary<BrepEdgeId, BrepEdgeTangency?>();
        var reported = new HashSet<BrepEdgeId>();
        var undecided = ImmutableArray.CreateBuilder<BrepEdgeId>();
        for (var i = 0; i < members.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = members[i];
            var edge = body.GetEdge(source);
            if (edge.StartVertex is { } first)
                Visit(source, first);
            if (edge.EndVertex is { } last && last != edge.StartVertex)
                Visit(source, last);
        }

        return new([.. members], undecided.ToImmutable());

        void Visit(BrepEdgeId source, BrepVertexId vertex)
        {
            if (adjacent[vertex.Index] is not { } candidates)
                return;
            bool? sourceConvexity = null;
            var measuredSource = false;
            foreach (var candidate in candidates)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (visited[candidate.Index] || skipped[candidate.Index] ||
                    !body.TryGetEdgeTurn(source, candidate, vertex, out var turn) || turn >= angleRadians)
                    continue;

                if (!measuredSource)
                {
                    sourceConvexity = body.GetEdgeConvexityAtVertex(source, vertex, angleRadians);
                    measuredSource = true;
                }
                var candidateConvexity = body.GetEdgeConvexityAtVertex(candidate, vertex, angleRadians);
                if (sourceConvexity.HasValue && candidateConvexity.HasValue && sourceConvexity != candidateConvexity)
                    continue;

                switch (ClassifyTangentChainEdge(body, candidate, angleRadians, classifications, cancellationToken))
                {
                    case BrepEdgeTangency.NotTangent:
                        visited[candidate.Index] = true;
                        members.Add(candidate);
                        break;
                    case BrepEdgeTangency.Undecided when reported.Add(candidate):
                        undecided.Add(candidate);
                        break;
                }
            }
        }
    }

    /// <summary>Finds the faces connected to the picks through certified smooth edges.</summary>
    /// <param name="record">The portable topology whose indices identify faces and edges.</param>
    /// <param name="pickedFaces">At least one starting face.</param>
    /// <param name="angleRadians">The maximum smoothness angle, strictly between zero and π/2.</param>
    /// <param name="cancellationToken">A token that cancels the walk.</param>
    /// <returns>The face chain and undecided edges, using the record's indices.</returns>
    public static BrepTangentChain<BrepFaceId> FindTangentFaceChain(BrepRecord record, ReadOnlySpan<BrepFaceId> pickedFaces,
        double angleRadians, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(record).FindTangentFaceChain(pickedFaces, angleRadians, cancellationToken);

    /// <summary>Finds the faces connected to the picks through certified smooth edges.</summary>
    /// <param name="body">The B-rep snapshot supplying the geometry and the topology IDs.</param>
    /// <param name="pickedFaces">At least one starting face.</param>
    /// <param name="angleRadians">The maximum smoothness angle, strictly between zero and π/2.</param>
    /// <param name="cancellationToken">A token that cancels the walk.</param>
    /// <returns>The face chain and undecided edges, using the snapshot's indices.</returns>
    /// <remarks>Boundary edges are examined in edge-index order.</remarks>
    /// <exception cref="ArgumentNullException">The snapshot is null.</exception>
    /// <exception cref="ArgumentException">The picks are empty.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle or a supplied face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">The walk was canceled.</exception>
    public static BrepTangentChain<BrepFaceId> FindTangentFaceChain(this Brep body, ReadOnlySpan<BrepFaceId> pickedFaces,
        double angleRadians, CancellationToken cancellationToken = default)
    {
        ValidateTangentChain(body, angleRadians, cancellationToken);
        if (pickedFaces.IsEmpty)
            throw new ArgumentException("At least one starting face is required.", nameof(pickedFaces));

        var visited = new bool[body.Faces.Length];
        var members = new List<BrepFaceId>();
        foreach (var id in pickedFaces)
        {
            if ((uint)id.Index >= visited.Length)
                throw new ArgumentOutOfRangeException(nameof(pickedFaces));
            AddFace(id);
        }
        var classifications = new Dictionary<BrepEdgeId, BrepEdgeTangency?>();
        var reported = new HashSet<BrepEdgeId>();
        var undecided = ImmutableArray.CreateBuilder<BrepEdgeId>();
        var boundary = new SortedSet<int>();
        for (var i = 0; i < members.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            boundary.Clear();
            foreach (var loop in body.GetFace(members[i]).Loops)
                foreach (var use in body.GetLoop(loop).Edges)
                    boundary.Add(use.Edge.Index);

            foreach (var index in boundary)
            {
                var edge = new BrepEdgeId(index);
                switch (ClassifyTangentChainEdge(body, edge, angleRadians, classifications, cancellationToken))
                {
                    case BrepEdgeTangency.Tangent:
                        foreach (var use in body.GetRadialEdgeUses(edge))
                            AddFace(use.Face);
                        break;
                    case BrepEdgeTangency.Undecided when reported.Add(edge):
                        undecided.Add(edge);
                        break;
                }
            }
        }

        return new([.. members], undecided.ToImmutable());

        void AddFace(BrepFaceId face)
        {
            if (visited[face.Index])
                return;
            visited[face.Index] = true;
            members.Add(face);
        }
    }

    private static BrepEdgeTangency? ClassifyTangentChainEdge(Brep body, BrepEdgeId edge, double angle,
        Dictionary<BrepEdgeId, BrepEdgeTangency?> cache, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (cache.TryGetValue(edge, out var classification))
            return classification;
        classification = body.GetEdgeTangency(edge, angle, cancellationToken)?.Tangency;
        cache.Add(edge, classification);
        return classification;
    }

    private static List<BrepEdgeId>?[] IndexVertexEdges(Brep body, CancellationToken cancellationToken)
    {
        var adjacent = new List<BrepEdgeId>?[body.Vertices.Length];
        var edges = body.Edges;
        for (var i = 0; i < edges.Length; i++)
        {
            if ((i & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[i];
            var id = new BrepEdgeId(i);
            if (edge.StartVertex is { } start)
                (adjacent[start.Index] ??= []).Add(id);
            if (edge.EndVertex is { } end && end != edge.StartVertex)
                (adjacent[end.Index] ??= []).Add(id);
        }
        return adjacent;
    }

    private static void ValidateTangentChain(Brep body, double angleRadians, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(angleRadians > 0 && angleRadians < Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        cancellationToken.ThrowIfCancellationRequested();
    }
}
