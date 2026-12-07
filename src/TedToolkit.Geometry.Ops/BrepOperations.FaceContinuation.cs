// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts faces_on_one_surface in SolidCore's solidcore-ops/src/pick.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Expands face picks through shared edges whose continuation is certified.</summary>
    /// <param name="record">The body whose indices identify the faces and edges.</param>
    /// <param name="pickedFaces">The starting faces in their requested order.</param>
    /// <param name="keepEdges">Edges that the walk must leave as boundaries.</param>
    /// <param name="cancellationToken">A token that cancels the walk.</param>
    /// <returns>Distinct starting faces followed by the faces reached in traversal order.</returns>
    public static ImmutableArray<BrepFaceId> FindFacesOnOneSurface(BrepRecord record, ReadOnlySpan<BrepFaceId> pickedFaces,
        ReadOnlySpan<BrepEdgeId> keepEdges = default, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(record).FindFacesOnOneSurface(pickedFaces, keepEdges, cancellationToken);

    /// <summary>Expands face picks through shared edges whose continuation is certified.</summary>
    /// <param name="body">The snapshot supplying the face and edge IDs.</param>
    /// <param name="pickedFaces">The starting faces in their requested order.</param>
    /// <param name="keepEdges">Edges that the walk must leave as boundaries.</param>
    /// <param name="cancellationToken">A token that cancels the walk.</param>
    /// <returns>Distinct starting faces followed by the faces reached in traversal order.</returns>
    /// <exception cref="ArgumentNullException">The snapshot is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A supplied face or edge ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">The walk was canceled.</exception>
    public static ImmutableArray<BrepFaceId> FindFacesOnOneSurface(this Brep body, ReadOnlySpan<BrepFaceId> pickedFaces,
        ReadOnlySpan<BrepEdgeId> keepEdges = default, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        var kept = new HashSet<BrepEdgeId>();
        foreach (var edge in keepEdges)
        {
            if ((uint)edge.Index >= body.Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(keepEdges));
            kept.Add(edge);
        }
        var member = new bool[body.Faces.Length];
        var faces = ImmutableArray.CreateBuilder<BrepFaceId>();
        foreach (var face in pickedFaces)
        {
            if ((uint)face.Index >= member.Length)
                throw new ArgumentOutOfRangeException(nameof(pickedFaces));
            Add(face);
        }

        var visitedEdges = new HashSet<BrepEdgeId>();
        for (var i = 0; i < faces.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = faces[i];
            var boundary = body.GetFace(face);
            var side = new BrepFaceUse(face, boundary.FirstSideIsReversed);
            visitedEdges.Clear();
            foreach (var loop in boundary.Loops)
                for (var j = 0; j < body.GetLoop(loop).TrimCount; j++)
                {
                    if (body.GetLoopTrim(side, loop, j).Edge is not { } edge)
                        continue;
                    if (kept.Contains(edge) || !visitedEdges.Add(edge))
                        continue;
                    foreach (var use in body.GetRadialEdgeUses(edge))
                        if (!member[use.Face.Index] && body.GetFaceContinuation(edge, face, use.Face) == BrepFaceContinuation.Proved)
                            Add(use.Face);
                }
        }

        return faces.ToImmutable();

        void Add(BrepFaceId face)
        {
            if (member[face.Index])
                return;
            member[face.Index] = true;
            faces.Add(face);
        }
    }
}
