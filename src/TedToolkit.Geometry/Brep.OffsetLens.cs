// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lens topology query in solidcore/src/offset/offset_executive/empty_lens.rs.

namespace TedToolkit.Geometry;

/// <summary>A bordering edge of a two-edge offset lens and the face across it.</summary>
/// <param name="Edge">The edge in the source snapshot.</param>
/// <param name="Neighbor">The adjacent face in the same snapshot.</param>
public readonly record struct BrepOffsetLensSide(BrepEdgeId Edge, BrepFaceId Neighbor);

/// <summary>The two sides and the distinct endpoints of a potential offset lens.</summary>
/// <param name="First">The first side around the face boundary.</param>
/// <param name="Second">The second side around the face boundary.</param>
/// <param name="Start">The intrinsic start vertex of the first edge.</param>
/// <param name="End">The intrinsic end vertex of the first edge.</param>
public readonly record struct BrepOffsetLens(BrepOffsetLensSide First, BrepOffsetLensSide Second, BrepVertexId Start, BrepVertexId End);

public sealed partial class Brep
{
    /// <summary>Finds a face with the two-edge topology of an offset lens.</summary>
    /// <param name="face">The face to inspect in the source solid.</param>
    /// <param name="cancellationToken">Cancels the vertex incidence search.</param>
    /// <returns>The two sides and their neighbors, or null when the source topology does not qualify.</returns>
    /// <remarks>Each edge must have a different neighboring face. Both endpoints must touch only the lens
    /// and its two neighbors. Whether the offset eliminates the lens depends on the displaced geometry.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepOffsetLens? GetOffsetLens(BrepFaceId face, CancellationToken cancellationToken = default)
    {
        var bodyFace = RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid || bodyFace.Loops.Length != 1)
            return null;
        var loop = GetLoop(bodyFace.Loops[0]);
        if (loop.TrimCount != 2 || loop.Edges.Length != 2)
            return null;

        var firstId = loop.Edges[0].Edge;
        var secondId = loop.Edges[1].Edge;
        var firstEdge = GetEdge(firstId);
        var secondEdge = GetEdge(secondId);
        if (firstId == secondId || firstEdge.StartVertex is not { } start || firstEdge.EndVertex is not { } end ||
            start == end || !((secondEdge.StartVertex == start && secondEdge.EndVertex == end) ||
                (secondEdge.StartVertex == end && secondEdge.EndVertex == start)) ||
            NeighborAcross(firstId) is not { } first || NeighborAcross(secondId) is not { } second || first == second)
            return null;
        var expected = new HashSet<BrepFaceId> { face, first, second };
        return IsLensEndpoint(start, expected) && IsLensEndpoint(end, expected)
            ? new(new(firstId, first), new(secondId, second), start, end) : null;

        BrepFaceId? NeighborAcross(BrepEdgeId edge)
        {
            var uses = GetRadialEdgeUses(edge);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                return null;
            return uses[0].Face == face ? uses[1].Face : uses[1].Face == face ? uses[0].Face : null;
        }

        bool IsLensEndpoint(BrepVertexId vertex, HashSet<BrepFaceId> wanted)
        {
            var attached = new HashSet<BrepFaceId>();
            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = _edges[i];
                if (edge.StartVertex != vertex && edge.EndVertex != vertex)
                    continue;
                foreach (var use in GetRadialEdgeUses(new(i)))
                    attached.Add(use.Face);
            }
            return attached.SetEquals(wanted);
        }
    }
}
