// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the point-shell copies in SolidCore's topology/brep/p3.rs::copy_vertices.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Copies selected vertices as independent point shells in the exterior region.</summary>
    /// <param name="vertices">Source IDs in output order. Repeated IDs create separate point shells.</param>
    /// <param name="destination">The body to append to, or null to create a point body.</param>
    /// <param name="cancellationToken">Cancels copying and assembly.</param>
    /// <returns>The resulting snapshot and the copied vertex IDs in input order.</returns>
    /// <remarks>Copies retain the source position and mass attribute and use the destination tolerance.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A source vertex ID is outside this snapshot.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (Brep Body, ImmutableArray<BrepVertexId> Vertices) CopyVertices(ReadOnlySpan<BrepVertexId> vertices,
        Brep? destination = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var tolerance = destination?.Tolerance ?? Tolerance;
        if (vertices.IsEmpty)
            return (destination ?? CreateEmptyBody(tolerance), []);

        var copies = new BrepVertex[vertices.Length];
        var shells = new BrepShell[vertices.Length];
        var members = new BrepShellId[vertices.Length];
        var ids = ImmutableArray.CreateBuilder<BrepVertexId>(vertices.Length);
        var offset = destination?._vertices.Length ?? 0;
        for (var i = 0; i < vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var index = vertices[i].Index;
            if ((uint)index >= (uint)_vertices.Length)
                throw new ArgumentOutOfRangeException(nameof(vertices), "The source vertex ID is outside the snapshot.");
            copies[i] = _vertices[index] with { Tolerance = tolerance };
            shells[i] = new(new(0), [], [], new(i));
            members[i] = new(i);
            ids.Add(new(checked(offset + i)));
        }

        var points = new Brep(copies, [], [], [], shells, [new(true, members)], tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        return (destination is null ? points : BrepStitcher.Compose([destination, points], preserveRadialOrder: true), ids.MoveToImmutable());
    }
}
