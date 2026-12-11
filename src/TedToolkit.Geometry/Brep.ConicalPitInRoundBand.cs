// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the kept conical pit in session/keep_features.rs and fork_eb883ad_keep_features.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? RoundBoxOverConicalPit(BrepEdgeRound round, BrepFaceId roof, BrepLoopId rim, double tolerance,
        CancellationToken token, out BrepFaceId band)
    {
        band = default;
        if (GetLoop(rim).Edges is not [var mouth] || GetEdge(mouth.Edge) is not { StartVertex: { } from, EndVertex: { } to } ||
            from != to || ReadIndependentRoundAttachment(roof, Math.Max(Tolerance, tolerance)) is not { ProjectsOut: false } pit ||
            GetFace(pit.Wall).SurfaceLabel is not ConeFaceLabel { HalfAngleRadians: > 0 } cone ||
            cone.Frame.ZAxis.Dot(pit.Outward) < 1 - 1e-12 || HasTiltedWall(GetFace(pit.Wall), pit.Outward) ||
            GetFace(pit.End).Loops is not [var floor] || GetLoop(floor).Edges is not [var floorRim] ||
            GetEdge(floorRim.Edge) is not { StartVertex: { } s, EndVertex: { } t } || s != t ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;

        var stockFaces = (BrepFace[])_faces.Clone();
        stockFaces[roof.Index] = GetFace(roof).WithLoops([GetFace(roof).Loops[0]]);
        var outside = Enumerable.Range(0, _faces.Length).Where(i => i != pit.Wall.Index && i != pit.End.Index)
            .Select(i => ReadOutwardFaceUse(new(i))).ToArray();
        var origins = new SupportOffsetLineage();
        var bare = CreateFootprintSolid(stockFaces, _loops, outside, Tolerance, origins);
        if (bare is not { Faces.Length: 6, Edges.Length: 12, Vertices.Length: 8 } || origins.Edges is not { } sources)
            return null;
        var guide = Array.FindIndex(sources, ids => ids.Length == 1 && ids[0] == round.Edge.Index);
        if (guide < 0 || !ExactRoundBuilder.TryRoundSelectedBoxEdges(bare, [new(new(guide), round.Radius)],
                out var rounded, out _, tolerance, token) || rounded._faces.Length != 7)
            return null;

        // Closing the original pit across its mouth retains both trimmed supports and their shared floor edge.
        var tool = CapFootprintBranch(roof, rim, [pit.Wall, pit.End], Tolerance, null, enclosesVoid: true);
        if (!tool.IsManifoldSolid || !tool.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !tool.CheckOutwardSolid(cancellationToken: token).IsOutward) return null;
        var cut = Boolean(rounded, tool, BrepBooleanOperation.Difference, cancellationToken: token);
        var roll = Array.FindIndex(cut._faces, f => f.SurfaceLabel is CylinderFaceLabel);
        var side = Array.FindIndex(cut._faces, f => f.SurfaceLabel is ConeFaceLabel retained && retained == cone);
        if (cut._faces.Length != 9 || roll < 0 || side < 0 || cut._faces[roll].Loops is not [_, var aperture] ||
            cut.GetLoop(aperture).Edges is not [var join] ||
            cut.GetEdge(join.Edge) is not { StartVertex: { } start, EndVertex: { } end } || start != end ||
            cut.GetRadialEdgeUses(join.Edge) is not [var left, var right] ||
            !(left.Face.Index == roll && right.Face.Index == side || left.Face.Index == side && right.Face.Index == roll) ||
            !cut.IsManifoldSolid || cut.GetMaterialCensus() != (1, 0) ||
            !cut.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !cut.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        band = new(roll);
        return cut;
    }
}
