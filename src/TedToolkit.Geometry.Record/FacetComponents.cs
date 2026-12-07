// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the topology-only partition in solidcore-record/src/facets.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>An oriented facet over three source vertex identifiers.</summary>
public readonly record struct FacetTriangleRecord(uint A, uint B, uint C)
{
    internal (uint From, uint To) Edge(int index) => index switch { 0 => (A, B), 1 => (B, C), _ => (C, A) };
}

/// <summary>The edge-incidence classification of a facet component.</summary>
public enum FacetClosure
{
    /// <summary>Each edge is used exactly twice with opposite directions.</summary>
    Closed,
    /// <summary>The winding is consistent and some edges occur once.</summary>
    Open,
    /// <summary>A collapsed edge, two same-direction uses or more than two uses occur.</summary>
    NonManifold,
}

/// <summary>An edge-connected component with its oriented facets in source order.</summary>
public sealed record FacetComponentRecord(ImmutableArray<FacetTriangleRecord> Triangles, FacetClosure Closure);

/// <summary>Classifies and partitions indexed facet connectivity.</summary>
public static class FacetComponents
{
    /// <summary>Partitions facets by shared edges, in order of first occurrence.</summary>
    /// <remarks>Vertex identifiers are opaque. Components that meet at a vertex remain separate.</remarks>
    public static ImmutableArray<FacetComponentRecord> GetComponents(ReadOnlySpan<FacetTriangleRecord> triangles)
    {
        var edgeUses = new Dictionary<(uint First, uint Second), List<(int Facet, bool Forward)>>();
        for (var i = 0; i < triangles.Length; i++)
        {
            for (var side = 0; side < 3; side++)
            {
                var (from, to) = triangles[i].Edge(side);
                var key = EdgeKey(from, to);
                if (!edgeUses.TryGetValue(key, out var uses))
                {
                    uses = [];
                    edgeUses.Add(key, uses);
                }
                uses.Add((i, from < to));
            }
        }

        var result = ImmutableArray.CreateBuilder<FacetComponentRecord>();
        var visited = new bool[triangles.Length];
        var pending = new Stack<int>();
        var group = new List<int>();
        for (var seed = 0; seed < triangles.Length; seed++)
        {
            if (visited[seed])
                continue;
            visited[seed] = true;
            pending.Push(seed);
            group.Clear();
            var closure = FacetClosure.Closed;
            while (pending.TryPop(out var facet))
            {
                group.Add(facet);
                for (var side = 0; side < 3; side++)
                {
                    var (from, to) = triangles[facet].Edge(side);
                    if (!edgeUses.Remove(EdgeKey(from, to), out var uses))
                        continue;
                    var edgeClosure = uses switch
                    {
                        [var first, var second] when from != to && first.Forward != second.Forward => FacetClosure.Closed,
                        [_] when from != to => FacetClosure.Open,
                        _ => FacetClosure.NonManifold,
                    };
                    if (edgeClosure > closure)
                        closure = edgeClosure;
                    foreach (var (neighbor, _) in uses)
                    {
                        if (visited[neighbor])
                            continue;
                        visited[neighbor] = true;
                        pending.Push(neighbor);
                    }
                }
            }
            group.Sort();
            var members = ImmutableArray.CreateBuilder<FacetTriangleRecord>(group.Count);
            foreach (var index in group)
                members.Add(triangles[index]);
            result.Add(new(members.MoveToImmutable(), closure));
        }
        return result.ToImmutable();
    }

    private static (uint First, uint Second) EdgeKey(uint from, uint to) => from <= to ? (from, to) : (to, from);
}
