// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the reference attribute propagation in SolidCore's topology/brep/p6.rs::copy_edges_with_context.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class BrepProvenance
{
    /// <summary>Copies selected edges as independent wires carrying their immutable application values.</summary>
    /// <param name="edges">Source edge IDs in output order. Repeated IDs create separate wires.</param>
    /// <param name="destination">The snapshot to append to, or null to create a wire body.</param>
    /// <param name="cancellationToken">Cancels copying and assembly.</param>
    /// <returns>The resulting snapshot and copied edge IDs in input order.</returns>
    /// <remarks>Each wire carries its source edge's values and the values at the corresponding start vertex.
    /// The end vertex carries values when both the source and the copy have distinct endpoints.
    /// The copies share the immutable value instances. Existing destination values retain their IDs.</remarks>
    /// <inheritdoc cref="Brep.CopyEdges" path="/exception"/>
    public (BrepProvenance Result, ImmutableArray<BrepEdgeId> Edges) CopyEdges(ReadOnlySpan<BrepEdgeId> edges,
        BrepProvenance? destination = null, CancellationToken cancellationToken = default)
    {
        var (body, copies) = Body.CopyEdges(edges, destination?.Body, cancellationToken);
        if (copies.IsEmpty)
            return (destination ?? new(body), copies);

        var empty = ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>>.Empty;
        var edgeValues = (destination?._edges ?? empty).ToBuilder();
        var vertexValues = (destination?._vertices ?? empty).ToBuilder();
        for (var i = 0; i < copies.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (_edges.TryGetValue(edges[i].Index, out var values))
                edgeValues.Add(copies[i].Index, values);

            var original = Body.GetEdge(edges[i]);
            var copy = body.GetEdge(copies[i]);
            CarryVertex(original.StartVertex!.Value, copy.StartVertex!.Value);
            if (original.StartVertex != original.EndVertex && copy.StartVertex != copy.EndVertex)
                CarryVertex(original.EndVertex!.Value, copy.EndVertex!.Value);
        }

        return (new(body, destination?._faces ?? empty, edgeValues.ToImmutable(), vertexValues.ToImmutable()), copies);

        void CarryVertex(BrepVertexId source, BrepVertexId target)
        {
            if (_vertices.TryGetValue(source.Index, out var values))
                vertexValues.Add(target.Index, values);
        }
    }
}
