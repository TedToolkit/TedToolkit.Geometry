// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/untrim.rs and topology/face/p1.rs::delete_inner_loop_with_kernel_callbacks.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Removes every inner loop of a face and optionally restores its outer boundary.</summary>
    /// <param name="face">The selected face in this snapshot.</param>
    /// <param name="restoreOuterBoundary">Whether to replace the outer trim with the support's parameter rectangle.</param>
    /// <param name="replaceInBody">Whether to return the whole body with the face replaced. Otherwise returns a face sheet.</param>
    /// <param name="cancellationToken">Cancels boundary processing.</param>
    /// <returns>A new snapshot containing the restored face.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="NotSupportedException">The requested edit requires an unsupported boundary or would detach shared topology.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep UntrimFace(BrepFaceId face, bool restoreOuterBoundary = false, bool replaceInBody = false,
        CancellationToken cancellationToken = default) =>
        UntrimFaceCore(face, [], true, restoreOuterBoundary, replaceInBody, cancellationToken);

    /// <summary>Removes the inner loops identified by boundary edges and optionally restores the outer boundary.</summary>
    /// <param name="face">The selected face in this snapshot.</param>
    /// <param name="holeEdges">An edge from each hole to remove. An empty selection is allowed for an outer-only edit.</param>
    /// <param name="restoreOuterBoundary">Whether to replace the outer trim with the support's parameter rectangle.</param>
    /// <param name="replaceInBody">Whether to return the whole body with the face replaced. Otherwise returns a face sheet.</param>
    /// <param name="cancellationToken">Cancels boundary processing.</param>
    /// <returns>A new snapshot containing the restored face.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A face or edge ID is outside the snapshot.</exception>
    /// <exception cref="ArgumentException">An edge belongs to no inner loop of the face, or no edit is selected.</exception>
    /// <exception cref="NotSupportedException">The requested edit requires an unsupported boundary or would detach shared topology.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep UntrimFace(BrepFaceId face, ReadOnlySpan<BrepEdgeId> holeEdges, bool restoreOuterBoundary = false,
        bool replaceInBody = false, CancellationToken cancellationToken = default) =>
        UntrimFaceCore(face, holeEdges, false, restoreOuterBoundary, replaceInBody, cancellationToken);

    private Brep UntrimFaceCore(BrepFaceId id, ReadOnlySpan<BrepEdgeId> holeEdges, bool allHoles, bool restoreOuterBoundary,
        bool replaceInBody, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var face = RequireFaceForQuery(id);
        if (!allHoles && holeEdges.IsEmpty && !restoreOuterBoundary)
            throw new ArgumentException("Select an inner loop or restore the outer boundary.", nameof(holeEdges));
        if (face.Loops.IsEmpty)
            throw new NotSupportedException("The face has no boundary loop.");
        var holes = face.Loops[1..];
        var removed = new HashSet<BrepLoopId>();
        if (allHoles)
        {
            foreach (var hole in holes)
                removed.Add(hole);
        }
        else
        {
            foreach (var edge in holeEdges)
            {
                if ((uint)edge.Index >= _edges.Length)
                    throw new ArgumentOutOfRangeException(nameof(holeEdges));
                BrepLoopId? found = null;
                foreach (var hole in holes)
                    foreach (var use in GetLoop(hole).Edges)
                        if (use.Edge == edge)
                            found = hole;
                if (found is not { } selected)
                    throw new ArgumentException("Each selected edge must belong to an inner loop of the face.", nameof(holeEdges));
                removed.Add(selected);
            }
        }

        if (replaceInBody)
            RequireDetachableUntrimBoundaries(id, face, removed, restoreOuterBoundary);
        var retained = new List<BrepLoopId>(face.Loops.Length);
        retained.Add(face.Loops[0]);
        foreach (var hole in holes)
            if (!removed.Contains(hole))
                retained.Add(hole);

        Brep? rectangle = null;
        if (restoreOuterBoundary)
        {
            rectangle = CreateUntrimRectangle(id, face, cancellationToken);
            retained[0] = new(_loops.Length);
        }
        var faceLoops = retained.ToArray();
        var replacement = rectangle is null ? face.WithLoops(faceLoops) :
            rectangle._faces[0].WithLoops(faceLoops, face.FirstSideIsReversed).WithMassAttribute(face.MassAttribute);
        var faces = replaceInBody ? (BrepFace[])_faces.Clone() : [replacement];
        var resultId = replaceInBody ? id : new BrepFaceId(0);
        faces[resultId.Index] = replacement;
        BrepShell[] shells = replaceInBody ? _shells : [new(new(0), [new(resultId, face.FirstSideIsReversed), new(resultId, !face.FirstSideIsReversed)])];
        BrepRegion[] regions = replaceInBody ? _regions : [new(true, [new(0)])];
        var result = BuildUntrimSnapshot(id, resultId, faces, shells, regions, rectangle, replaceInBody, cancellationToken);
        if (restoreOuterBoundary && retained.Count > 1 && result.CheckFaceLoops(resultId, checkIntersections: true, cancellationToken).Length != 0)
            throw new NotSupportedException("A retained hole could not be validated in the restored boundary.");
        return result;
    }

    private void RequireDetachableUntrimBoundaries(BrepFaceId id, BrepFace face, HashSet<BrepLoopId> removed,
        bool restoreOuterBoundary)
    {
        if (removed.Count == 0 && !restoreOuterBoundary)
            return;
        var detached = new HashSet<BrepVertexId>();
        var kept = new HashSet<BrepVertexId>();
        foreach (var loop in face.Loops)
        {
            if (restoreOuterBoundary || removed.Contains(loop))
            {
                foreach (var edge in GetLoop(loop).Edges)
                    foreach (var occurrence in GetRadialEdgeUses(edge.Edge))
                        if (occurrence.Face != id || face.Loops[occurrence.LoopIndex] != loop)
                            throw new NotSupportedException("The boundary is shared with another loop or face.");
            }
            if (removed.Contains(loop) || restoreOuterBoundary && loop == face.Loops[0])
                AddLoopVertices(GetLoop(loop), detached);
            else
                AddLoopVertices(GetLoop(loop), kept);
        }
        detached.ExceptWith(kept);
        if (detached.Count == 0)
            return;
        for (var i = 0; i < _faces.Length; i++)
            if (i != id.Index && GetFaceBoundary(_faces[i]).Vertices.Any(detached.Contains))
                throw new NotSupportedException("The boundary connects the face to another face at a vertex.");
        foreach (var shell in _shells)
        {
            if (shell.Vertex is { } vertex && detached.Contains(vertex))
                throw new NotSupportedException("The boundary is connected to a point shell.");
            foreach (var edgeId in shell.WireEdges)
            {
                var edge = GetEdge(edgeId);
                if (edge.StartVertex is { } start && detached.Contains(start) || edge.EndVertex is { } end && detached.Contains(end))
                    throw new NotSupportedException("The boundary connects the face to a wire.");
            }
        }
    }

    private void AddLoopVertices(BrepLoop loop, HashSet<BrepVertexId> vertices)
    {
        if (loop.Vertex is { } point)
            vertices.Add(point);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.SingularVertex is { } vertex)
                vertices.Add(vertex);
            if (trim.Edge is not { } edgeId)
                continue;
            var edge = GetEdge(edgeId);
            if (edge.StartVertex is { } start)
                vertices.Add(start);
            if (edge.EndVertex is { } end)
                vertices.Add(end);
        }
    }

    private Brep CreateUntrimRectangle(BrepFaceId id, BrepFace face, CancellationToken cancellationToken)
    {
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            throw new NotSupportedException("Outer restoration of this procedural support is unavailable.");
        var spline = face.NurbsForm;
        var domain = spline.ActiveSurfaceBounds;
        if (face.Plane is not null || face.SurfaceLabel is not null)
        {
            if (GetFaceLoopOrientation(id, face.Loops[0], out domain, cancellationToken: cancellationToken) == BrepLoopOrientation.Undetermined ||
                !(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
                throw new NotSupportedException("The original outer loop has no usable parameter rectangle.");
        }
        if (face.Plane is { } plane)
            return BrepPrimitives.CreatePlanarRectangle(plane, domain);
        if (!spline.ActiveSurfaceBounds.Contains(domain.Min) || !spline.ActiveSurfaceBounds.Contains(domain.Max))
            throw new NotSupportedException("The outer rectangle lies outside the authored spline chart.");
        var rect = BrepPrimitives.CreateRectangularSplineSheet(domain == spline.ActiveSurfaceBounds ? spline : spline.Extract(domain), face.SurfaceLabel);
        for (var i = 0; i < rect._vertices.Length; i++)
            for (var j = 0; j < i; j++)
                if (rect._vertices[i].Point == rect._vertices[j].Point)
                    throw new NotSupportedException("The restored rectangle has a singular or identified corner.");
        return rect;
    }

    private Brep BuildUntrimSnapshot(BrepFaceId sourceId, BrepFaceId resultId, BrepFace[] faces, BrepShell[] shells,
        BrepRegion[] regions, Brep? rectangle, bool replaceInBody, CancellationToken cancellationToken)
    {
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var vertexMap = new Dictionary<BrepVertexId, BrepVertexId>();
        var edgeMap = new Dictionary<BrepEdgeId, BrepEdgeId>();
        var loopMap = new Dictionary<BrepLoopId, BrepLoopId>();
        var oldLoops = _faces[sourceId.Index].Loops.ToArray();
        var keptLoops = faces[resultId.Index].Loops.ToArray();
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            faces[i] = faces[i].WithLoops(Array.ConvertAll(faces[i].Loops.ToArray(), CopyLoop));
        }
        var rebuiltShells = Array.ConvertAll(shells, shell => new BrepShell(shell.Region, shell.Faces.ToArray(),
            Array.ConvertAll(shell.WireEdges.ToArray(), CopyEdge), CopyVertex(shell.Vertex)));
        var radial = _authoredRadialUses is null ? null : new BrepEdgeUseReference[]?[edges.Count];
        if (radial is not null)
        {
            foreach (var (before, after) in edgeMap)
            {
                if ((uint)before.Index >= _edges.Length || GetAuthoredRadialUses(before.Index) is not { } authored)
                    continue;
                var kept = new List<BrepEdgeUseReference>(authored.Length);
                foreach (var use in authored)
                {
                    if (use.Face == sourceId)
                    {
                        var index = Array.IndexOf(keptLoops, oldLoops[use.LoopIndex]);
                        if (index >= 0)
                            kept.Add(use with { Face = resultId, LoopIndex = index });
                    }
                    else if (replaceInBody)
                        kept.Add(use);
                }
                radial[after.Index] = kept.ToArray();
            }
        }
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces, rebuiltShells, regions, radial, tolerance: Tolerance);

        BrepVertexId? CopyVertex(BrepVertexId? vertex)
        {
            if (vertex is not { } before)
                return null;
            if (!vertexMap.TryGetValue(before, out var after))
            {
                var index = before.Index;
                vertexMap.Add(before, after = new(vertices.Count));
                vertices.Add(index < _vertices.Length ? _vertices[index] : rectangle!._vertices[index - _vertices.Length]);
            }
            return after;
        }

        BrepEdgeId CopyEdge(BrepEdgeId before)
        {
            if (edgeMap.TryGetValue(before, out var after))
                return after;
            var index = before.Index;
            var edge = index < _edges.Length ? _edges[index] : rectangle!._edges[index - _edges.Length];
            var offset = index < _edges.Length ? 0 : _vertices.Length;
            edgeMap.Add(before, after = new(edges.Count));
            edges.Add(edge with
            {
                StartVertex = CopyVertex(Offset(edge.StartVertex, offset)),
                EndVertex = CopyVertex(Offset(edge.EndVertex, offset)),
            });
            return after;
        }

        BrepLoopId CopyLoop(BrepLoopId before)
        {
            if (loopMap.TryGetValue(before, out var after))
                return after;
            cancellationToken.ThrowIfCancellationRequested();
            var isRectangle = before.Index == _loops.Length;
            var loop = isRectangle ? rectangle!._loops[0] : _loops[before.Index];
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = loop.GetTrim(i);
                trims[i] = trim with
                {
                    Edge = trim.Edge is { } edge ? CopyEdge(new(edge.Index + (isRectangle ? _edges.Length : 0))) : null,
                    SingularVertex = CopyVertex(Offset(trim.SingularVertex, isRectangle ? _vertices.Length : 0)),
                };
            }
            loopMap.Add(before, after = new(loops.Count));
            loops.Add(new(trims, CopyVertex(Offset(loop.Vertex, isRectangle ? _vertices.Length : 0))));
            return after;
        }

        static BrepVertexId? Offset(BrepVertexId? vertex, int offset) => vertex is { } id ? new(id.Index + offset) : null;
    }
}
