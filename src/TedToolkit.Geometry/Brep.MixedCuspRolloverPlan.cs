// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/blend_corner/rollover.rs::{concave_chain,concave_chain_ends,meets_cliff}.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record MixedCuspRolloverPlan(BrepEdgeId Remnant, BrepEdgeId ConvexEndArc,
        BrepFaceId EndFace, BrepFaceId ConvexRoundFace, BrepVertexId Joint, BrepVertexId[] CliffEnds);

    /// <summary>Reads the two pieces of the concave pass after a single convex cusp lead.</summary>
    /// <remarks>The lead edit preserves the remnant's source edge ID and gives the new face ID.
    /// For this bounded form there is one material-side continuation and no unselected G1
    /// run-on. Edges shared by the earlier round are walked before reading cliff ends.</remarks>
    internal bool TryReadMixedCuspRolloverPlan(BrepEdgeId remnant, BrepFaceId convexRound, CancellationToken cancellationToken,
        [NotNullWhen(true)] out MixedCuspRolloverPlan? plan)
    {
        plan = null;
        const double tangent = .5 * Math.PI / 180;
        cancellationToken.ThrowIfCancellationRequested();
        if (!ReadCuspRoundUse(remnant, cancellationToken, out var remainderConvex) || remainderConvex ||
            GetEdge(remnant) is not { StartVertex: { } a, EndVertex: { } b } || a == b)
            return false;

        BrepEdgeId? endArc = null;
        BrepVertexId joint = default;
        foreach (var at in new[] { a, b })
        {
            foreach (var candidate in CuspIncidentEdges(at))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (candidate == remnant || !TouchesCuspRoundFace(candidate, convexRound) ||
                    !CuspContinues(remnant, candidate, at, tangent))
                    continue;
                if (!ReadCuspRoundUse(candidate, cancellationToken, out var convex))
                    return false;
                if (convex)
                    continue;
                if (endArc.HasValue)
                    return false;
                (endArc, joint) = (candidate, at);
            }
        }

        if (endArc is not { } arc || GetEdge(arc) is not { StartVertex: { } from, EndVertex: { } to } || from == to ||
            !TryReadStraightWedgeMaterial(arc, out var first, out _, out var second, out _) ||
            first.Face != convexRound && second.Face != convexRound)
            return false;
        var tail = from == joint ? to : from;
        var endFace = first.Face == convexRound ? second.Face : first.Face;

        // The generic native walk follows further pieces only across a G1 seam.
        // Keep this path scoped to the two pieces whose chain is complete.
        if (HasOtherContinuation(remnant, a, arc) || HasOtherContinuation(remnant, b, arc) ||
            HasOtherContinuation(arc, tail, remnant) ||
            HasOtherContinuation(arc, joint, remnant))
            return false;

        var cliffEnds = new List<BrepVertexId>(2);
        if (!ReadCliffEnds(remnant) || !ReadCliffEnds(arc))
            return false;
        plan = new(remnant, arc, endFace, convexRound, joint, [.. cliffEnds]);
        return true;

        bool HasOtherContinuation(BrepEdgeId id, BrepVertexId at, BrepEdgeId paired)
        {
            var otherEdges = CuspIncidentEdges(at).Where(edge => edge != id).ToArray();
            foreach (var next in otherEdges)
                if (next != paired && TouchesCuspRoundFace(next, convexRound) && CuspContinues(id, next, at, tangent) &&
                    (!ReadCuspRoundUse(next, cancellationToken, out var convex) || !convex))
                    return true;

            // side_edgeuse_across_seam_vertex continues a curve only with the same two
            // adjacent faces and a self-seam of one of them at a three-edge vertex.
            // This path is bounded to the chain with no such continuation.
            return otherEdges is [var x, var y] &&
                GetRadialEdgeUses(id) is [var first, var second] && first.Face != second.Face &&
                (IsSeamContinuation(x, y, first.Face, second.Face) || IsSeamContinuation(y, x, first.Face, second.Face));

            bool IsSeamContinuation(BrepEdgeId seam, BrepEdgeId continuation, BrepFaceId one, BrepFaceId two) =>
                continuation != paired &&
                GetRadialEdgeUses(seam) is [var a, var b] && a.Face == b.Face && (a.Face == one || a.Face == two) &&
                GetRadialEdgeUses(continuation) is [var c, var d] &&
                (c.Face == one && d.Face == two || c.Face == two && d.Face == one) &&
                CuspContinues(id, continuation, at, tangent);
        }

        bool ReadCliffEnds(BrepEdgeId id)
        {
            if (!TryReadCuspEndArcFaces(id, tangent, out var cylinder, out var plane))
                return true;
            var curve = GetEdge(id);
            if (curve.StartVertex is not { } start || curve.EndVertex is not { } end || start == end)
                return true;
            foreach (var at in new[] { start, end })
            {
                var smoothSide = false;
                var sharpRim = false;
                foreach (var neighbor in CuspIncidentEdges(at))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (neighbor == id || GetEdge(neighbor).StartVertex == GetEdge(neighbor).EndVertex)
                        continue;
                    var meetsCylinder = TouchesCuspRoundFace(neighbor, cylinder);
                    var meetsPlane = TouchesCuspRoundFace(neighbor, plane);
                    if (meetsCylinder == meetsPlane)
                        continue;
                    if (!TryReadCuspTangentFaces(neighbor, at, tangent, out var smooth))
                        return false;
                    if (meetsCylinder)
                        smoothSide |= smooth;
                    else if (!smooth)
                    {
                        if (!ReadCuspRoundUse(neighbor, cancellationToken, out var convex))
                            return false;
                        sharpRim |= convex;
                    }
                }
                if (smoothSide && sharpRim && !cliffEnds.Contains(at))
                    cliffEnds.Add(at);
            }
            return true;
        }
    }

    private IEnumerable<BrepEdgeId> CuspIncidentEdges(BrepVertexId vertex)
    {
        for (var i = 0; i < _edges.Length; i++)
            if (_edges[i].StartVertex == vertex || _edges[i].EndVertex == vertex)
                yield return new(i);
    }

    private bool TouchesCuspRoundFace(BrepEdgeId edge, BrepFaceId face)
    {
        foreach (var use in GetRadialEdgeUses(edge))
            if (use.Face == face)
                return true;
        return false;
    }

    private bool CuspContinues(BrepEdgeId first, BrepEdgeId second, BrepVertexId vertex, double tangent) =>
        TryGetEdgeLeavingDirection(first, vertex, out var a) && TryGetEdgeLeavingDirection(second, vertex, out var b) &&
        Math.Atan2(a.Cross(b).Length, Math.Abs(a.Dot(b))) < tangent;

    private bool ReadCuspRoundUse(BrepEdgeId id, CancellationToken cancellationToken, out bool convex)
    {
        convex = false;
        if (!TryReadStraightWedgeMaterial(id, out var use, out var material, out _, out _) ||
            IsRadialSectorConvex(use, material, 10, cancellationToken: cancellationToken) is not { } isConcave)
            return false;
        // The B-rep query's positive radial sector on the material-side occurrence is a
        // concave fillet edge, matching fillet_solver/p5/rails_fit.rs::is_concave_edge.
        convex = !isConcave;
        return true;
    }

    private bool TryReadCuspEndArcFaces(BrepEdgeId edge, double tangent, out BrepFaceId cylinder, out BrepFaceId plane)
    {
        cylinder = plane = default;
        if (GetRadialEdgeUses(edge) is not [var first, var second] || first.Face == second.Face)
            return false;
        if (GetFace(second.Face).SurfaceLabel is CylinderFaceLabel)
            (first, second) = (second, first);
        if (GetFace(first.Face).SurfaceLabel is not CylinderFaceLabel label ||
            GetFace(second.Face).Plane is not { } chart ||
            Math.Atan2(label.Frame.ZAxis.Cross(chart.Normal).Length,
                Math.Abs(label.Frame.ZAxis.Dot(chart.Normal))) >= tangent)
            return false;
        (cylinder, plane) = (first.Face, second.Face);
        return true;
    }

    private bool TryReadCuspTangentFaces(BrepEdgeId id, BrepVertexId at, double tangent, out bool smooth)
    {
        smooth = false;
        if (!TryReadStraightWedgeMaterial(id, out var first, out var a, out var second, out var b))
            return false;
        var edge = GetEdge(id);
        var parameter = edge.StartVertex == at ? edge.Interval.Min : edge.Interval.Max;
        if (!TryGetEdgeUseBinormal(first, parameter, a, out var n1) ||
            !TryGetEdgeUseBinormal(second, parameter, b, out var n2))
            return false;
        var dot = n1.FaceNormal.Dot(n2.FaceNormal);
        smooth = dot > 0 && Math.Atan2(n1.FaceNormal.Cross(n2.FaceNormal).Length, dot) < tangent;
        return true;
    }
}
