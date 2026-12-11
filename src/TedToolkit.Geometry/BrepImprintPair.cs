// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts common_edges/common_vertices (boolean/merge/p4/kernel_adapter.rs) and operand-local
// endpoint placement (arena_pair.rs and boolean/topology_intersector/p1.rs::place).

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The imprinted snapshots and the one-to-one relationships established by their common sections and contacts.</summary>
public sealed class BrepImprintPair
{
    private BrepImprintPair(Brep first, Brep second, ImmutableArray<(BrepEdgeId, BrepEdgeId)> edges,
        ImmutableArray<(BrepVertexId, BrepVertexId)> vertices) =>
        (First, Second, Edges, Vertices) = (first, second, edges, vertices);

    /// <summary>The imprinted first operand.</summary>
    public Brep First { get; }

    /// <summary>The imprinted second operand.</summary>
    public Brep Second { get; }

    /// <summary>Common section edges in first-operand order. Each index belongs to its named snapshot.</summary>
    public ImmutableArray<(BrepEdgeId First, BrepEdgeId Second)> Edges { get; }

    /// <summary>Common contact vertices in first-operand order, including isolated contacts.</summary>
    public ImmutableArray<(BrepVertexId First, BrepVertexId Second)> Vertices { get; }

    internal static BrepImprintPair FromSections(ProtoFaceSectionImprint first, ProtoFaceSectionImprint second,
        CancellationToken cancellationToken)
    {
        IEnumerable<(BrepEdgeId, BrepEdgeId)> CommonEdges()
        {
            foreach (var (key, edge) in first.Edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!key.IsSecond && second.Edges.TryGetValue((key.Edge, true), out var mate))
                    yield return (edge, mate);
            }
        }
        IEnumerable<(BrepVertexId, BrepVertexId)> CommonVertices()
        {
            foreach (var (key, vertex) in first.Vertices)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!key.IsSecond && second.Vertices.TryGetValue(key with { IsSecond = true }, out var mate))
                    yield return (vertex, mate);
            }
        }
        return new(first.Body, second.Body,
            Common(CommonEdges(), static id => id.Index, PlaceEdge),
            Common(CommonVertices(), static id => id.Index, static (body, vertex) => new(VertexPoint(body, vertex), null)));

        ImmutableArray<(T, T)> Common<T>(IEnumerable<(T, T)> pairs, Func<T, int> index,
            Func<Brep, T, BrepImprintEntity> place) where T : struct
        {
            var other = new Dictionary<T, T>();
            var primary = new Dictionary<T, T>();
            foreach (var (a, b) in pairs)
            {
                if (other.TryGetValue(a, out var oldB) && !oldB.Equals(b))
                    throw new BrepImprintConflictException(false, place(first.Body, a), place(second.Body, oldB), place(second.Body, b));
                if (primary.TryGetValue(b, out var oldA) && !oldA.Equals(a))
                    throw new BrepImprintConflictException(true, place(second.Body, b), place(first.Body, oldA), place(first.Body, a));
                other[a] = b;
                primary[b] = a;
            }
            return [.. other.OrderBy(pair => index(pair.Key)).Select(pair => (pair.Key, pair.Value))];
        }
    }

    private static BrepImprintEntity PlaceEdge(Brep body, BrepEdgeId edge)
    {
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            return default;
        var value = body.GetEdge(edge);
        return VertexPoint(body, value.StartVertex) is { } a && VertexPoint(body, value.EndVertex) is { } b
            ? new(a, b) : default;
    }

    private static Point3d? VertexPoint(Brep body, BrepVertexId? id) =>
        id is { } vertex && (uint)vertex.Index < (uint)body.Vertices.Length ? body.GetVertex(vertex).Point : null;
}

/// <summary>The location of a conflicting entity. A vertex has a start point, an edge has both endpoints,
/// and an entity without endpoint topology has neither.</summary>
/// <param name="Start">The vertex position or the start of an edge.</param>
/// <param name="End">The end of an edge.</param>
public readonly record struct BrepImprintEntity(Point3d? Start, Point3d? End);

/// <summary>A Boolean imprint tried to relate an entity to two different mates.</summary>
public sealed class BrepImprintConflictException : InvalidOperationException
{
    internal BrepImprintConflictException(bool isSecond, BrepImprintEntity entity, BrepImprintEntity mate, BrepImprintEntity requested)
        : base("An imprinted entity already has a different mate.") =>
        (IsSecond, Entity, Mate, Requested) = (isSecond, entity, mate, requested);

    /// <summary>True when the conflicting entity belongs to the second operand.</summary>
    public bool IsSecond { get; }

    /// <summary>The operand entity whose mate was already established.</summary>
    public BrepImprintEntity Entity { get; }

    /// <summary>The existing mate in the opposite operand.</summary>
    public BrepImprintEntity Mate { get; }

    /// <summary>The proposed mate in the opposite operand.</summary>
    public BrepImprintEntity Requested { get; }
}
