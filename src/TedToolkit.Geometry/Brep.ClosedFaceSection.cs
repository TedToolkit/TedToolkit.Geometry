// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the separating same-vertex case and loop reassignment in topology/brep/p9.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private (Brep Body, BrepEdgeId Edge, BrepFaceId? NewFace) SplitFaceAlongClosedSection(BrepFaceId id, BrepEdge section,
        BoundedUvCurve trim, BSplineCurve uv, int vertexLoop, double tolerance, CancellationToken cancellationToken)
    {
        if (!UvLoopArea.TryEnclose([(uv, false)], out var area, cancellationToken) || area.Low <= 0 && area.High >= 0)
            throw new InvalidOperationException("The closed section has no certified UV winding direction.");
        var face = GetFace(id);
        var edge = new BrepEdgeId(_edges.Length);
        var newFace = new BrepFaceId(_faces.Length);
        var ring = new BrepLoopId(_loops.Length);
        var reverseInnerBoundary = area.High < 0;
        BrepLoop[] loops = [.. _loops, new(new BrepTrim[] { new(edge, null, reverseInnerBoundary, trim) })];
        loops[face.Loops[vertexLoop].Index] = new(new BrepTrim[] { new(edge, null, !reverseInnerBoundary, trim) });
        BrepEdge[] edges = [.. _edges, section];
        var draft = new Brep(_vertices, edges, loops, _faces, _shells, _regions, tolerance: Tolerance);
        var interior = new FaceUvRegion(draft, face.WithLoops([ring]));
        var retained = new List<BrepLoopId> { face.Loops[0] };
        var inside = new List<BrepLoopId> { ring };
        var owners = new (BrepFaceId Face, int Index)[face.Loops.Length];
        owners[0] = (id, 0);
        for (var i = 1; i < face.Loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = face.Loops[i];
            var location = i == vertexLoop ? FaceUvRegion.UvLocation.Outside : interior.Classify(ReadLoopWitness(face, loop, tolerance), out _);
            if (location == FaceUvRegion.UvLocation.Boundary)
                throw new InvalidOperationException("An existing inner loop touches the closed section.");
            var isInside = location == FaceUvRegion.UvLocation.Inside;
            var owner = isInside ? inside : retained;
            owners[i] = (isInside ? newFace : id, owner.Count);
            owner.Add(loop);
        }

        return FinishFaceSectionSplit(id, edges, loops, retained, inside, Remap,
            new(id, owners[vertexLoop].Index, 0, !reverseInnerBoundary), new(newFace, 0, 0, reverseInnerBoundary), cancellationToken);

        BrepEdgeUseReference Remap(BrepEdgeUseReference use) => use.Face == id
            ? use with { Face = owners[use.LoopIndex].Face, LoopIndex = owners[use.LoopIndex].Index }
            : use;
    }
}
