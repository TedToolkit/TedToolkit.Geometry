// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts reference attribute copying in sweep/topology_sweep/access.rs and store/merge.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class BrepProvenance
{
    /// <summary>Copies selected vertices with their immutable application values.</summary>
    /// <param name="vertices">Source vertex IDs in output order. Repeated IDs produce separate vertices.</param>
    /// <param name="destination">The snapshot to append to, or null to create a point body.</param>
    /// <param name="cancellationToken">Cancels copying and assembly.</param>
    /// <returns>The resulting snapshot and copied vertex IDs in input order.</returns>
    /// <remarks>Each copy carries the same value instances as its source vertex. Existing destination geometry
    /// and values retain their IDs. These copies invoke no application edit rules.</remarks>
    /// <inheritdoc cref="Brep.CopyVertices" path="/exception"/>
    public (BrepProvenance Result, ImmutableArray<BrepVertexId> Vertices) CopyVertices(ReadOnlySpan<BrepVertexId> vertices,
        BrepProvenance? destination = null, CancellationToken cancellationToken = default)
    {
        var (body, copies) = Body.CopyVertices(vertices, destination?.Body, cancellationToken);
        if (copies.IsEmpty)
            return (destination ?? new(body), copies);

        var empty = ImmutableDictionary<int, ImmutableDictionary<ulong, ICarried>>.Empty;
        var carried = (destination?._vertices ?? empty).ToBuilder();
        for (var i = 0; i < copies.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (_vertices.TryGetValue(vertices[i].Index, out var values))
                carried.Add(copies[i].Index, values);
        }

        return (new(body, destination?._faces ?? empty, destination?._edges ?? empty, carried.ToImmutable()), copies);
    }
}
