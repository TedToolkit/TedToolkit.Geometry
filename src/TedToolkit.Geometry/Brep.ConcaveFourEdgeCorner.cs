// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_corner/topology/concave_4x2.rs and the corresponding Nx2 corner failures.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A geometric refusal encountered while building a two-guide corner.</summary>
public enum BrepTwoGuideCornerFailure
{
    /// <summary>More than four edges meet around the corner.</summary>
    MoreThanFourEdges,
    /// <summary>The second selected guide has no occurrence on the four-edge ring.</summary>
    BlendedEdgeOffRing,
    /// <summary>The two guides are adjacent in a four-edge ring.</summary>
    AdjacentBlendedEdges,
    /// <summary>Both side edges lie on the concave side of the two guides.</summary>
    NoConvexSideEdge,
}

/// <summary>A corner vertex located on a side-edge occurrence or on a support face, and its optional mate index.</summary>
public readonly record struct BrepFilletCornerVertex(BrepEdgeUseReference? EdgeUse, BrepFaceId? Face, int? Mate);

/// <summary>An end of the rail running along a guide on the indicated support. The vertex indexes the corner topology.</summary>
public readonly record struct BrepFilletCornerRail(BrepEdgeId Guide, BrepFaceId Support, int Vertex);

/// <summary>A directed corner boundary. A guide owns a cross section, and a face owns a rail/rail interpolation.</summary>
public readonly record struct BrepFilletCornerBoundary(int Start, int End, BrepEdgeId? Guide, BrepFaceId? Face);

/// <summary>The pseudo topology of a mixed four-edge corner before its rails and sections receive spatial curves.</summary>
public sealed record BrepConcaveFourEdgeCorner(ImmutableArray<BrepFilletCornerVertex> Vertices,
    ImmutableArray<BrepFilletCornerRail> Rails, ImmutableArray<BrepFilletCornerBoundary> Boundary);

public sealed partial class Brep
{
    private readonly record struct FourEdgeArm(BrepEdgeId Edge, BrepEdgeUseReference Outgoing, BrepFaceUse OutgoingSide,
        BrepEdgeUseReference Incoming, BrepFaceUse IncomingSide);

    /// <summary>Constructs the three-sided fillet corner at two opposite guides when exactly one side is concave.</summary>
    /// <remarks>The selected material fan must have two distinct faces across each open edge. A regular corner with
    /// two nonconcave sides uses a different builder and returns false with no geometric refusal.</remarks>
    public bool TryBuildConcaveFourEdgeCorner(BrepVertexId vertex, BrepEdgeId firstGuide, BrepEdgeId secondGuide,
        [NotNullWhen(true)] out BrepConcaveFourEdgeCorner? corner, out BrepTwoGuideCornerFailure? failure,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)vertex.Index >= (uint)_vertices.Length || (uint)firstGuide.Index >= (uint)_edges.Length ||
            (uint)secondGuide.Index >= (uint)_edges.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        if (firstGuide == secondGuide)
            throw new ArgumentException("The two corner guides must be distinct.", nameof(secondGuide));
        corner = null;
        failure = null;
        var ring = new List<FourEdgeArm>(4);
        var seen = new HashSet<BrepEdgeId>();
        var current = firstGuide;
        do
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!seen.Add(current) || !TryReadFourEdgeArm(current, vertex, out var arm))
                return false;
            ring.Add(arm);
            var loop = GetLoop(GetFace(arm.Outgoing.Face).Loops[arm.Outgoing.LoopIndex]);
            var preceding = (arm.Outgoing.TrimIndex + (arm.OutgoingSide.IsReversed ? 1 : loop.TrimCount - 1)) % loop.TrimCount;
            var trim = loop.GetTrim(preceding);
            if (trim.Edge is not { } next || next == arm.Edge || ReadEndpoint(next, !(trim.IsReversed ^ arm.OutgoingSide.IsReversed)) != vertex)
                return false;
            if (!TryReadFourEdgeArm(next, vertex, out var across) || across.Incoming.Face != arm.Outgoing.Face ||
                across.Incoming.LoopIndex != arm.Outgoing.LoopIndex || across.Incoming.TrimIndex != preceding)
                return false;
            current = next;
        } while (current != firstGuide);

        if (ring.Count > 4)
        {
            failure = BrepTwoGuideCornerFailure.MoreThanFourEdges;
            return false;
        }
        if (ring.Count != 4)
            return false;
        var secondIndex = ring.FindIndex(a => a.Edge == secondGuide);
        if (secondIndex < 0)
        {
            failure = BrepTwoGuideCornerFailure.BlendedEdgeOffRing;
            return false;
        }
        if (secondIndex != 2)
        {
            failure = BrepTwoGuideCornerFailure.AdjacentBlendedEdges;
            return false;
        }

        var first = ring[0];
        var second = ring[2];
        if (!CheckSide(ring[1], out var concaveA) || !CheckSide(ring[3], out var concaveB))
            return false;
        if (concaveA == concaveB)
        {
            if (concaveA)
                failure = BrepTwoGuideCornerFailure.NoConvexSideEdge;
            return false;
        }
        var concave = concaveA ? ring[1] : ring[3];
        if (!TryGetEdgeLeavingDirection(concave.Edge, vertex, out var sideTangent) ||
            !TryGetEdgeLeavingDirection(first.Edge, vertex, out var firstTangent) ||
            !TryGetEdgeLeavingDirection(second.Edge, vertex, out var secondTangent))
            return false;
        var firstOnFace = sideTangent.AngleTo(firstTangent) > sideTangent.AngleTo(secondTangent);
        var concaveGuide = firstOnFace ? firstGuide : secondGuide;
        var convexGuide = firstOnFace ? secondGuide : firstGuide;
        var convexIndex = concaveA ? 1 : 0;
        var vertices = new BrepFilletCornerVertex[3];
        var rails = new BrepFilletCornerRail[4];
        for (var i = 0; i < 2; ++i)
        {
            var side = ring[2*i + 1];
            var onFirst = i == 0 ? side.Incoming : side.Outgoing;
            var onSecond = i == 0 ? side.Outgoing : side.Incoming;
            if (i == convexIndex)
                vertices[i] = new(onFirst, null, 2);
            else
            {
                vertices[i] = new(firstOnFace ? onSecond : onFirst, null, null);
                vertices[2] = new(null, firstOnFace ? onFirst.Face : onSecond.Face, convexIndex);
            }
            rails[2*i] = new(firstGuide, onFirst.Face, i != convexIndex && firstOnFace ? 2 : i);
            rails[2*i+1] = new(secondGuide, onSecond.Face, i != convexIndex && !firstOnFace ? 2 : i);
        }
        var edges = new BrepFilletCornerBoundary[3];
        for (var i = 0; i < 3; ++i)
        {
            var previous = (i+2)%3;
            edges[i] = i == 1 || i == convexIndex || previous == convexIndex ?
                new(previous, i, i == 1 ? convexGuide : concaveGuide, null) :
                new(previous, i, null, vertices[2].Face);
        }
        corner = new([..vertices], [..rails], [..edges]);
        return true;

        bool CheckSide(FourEdgeArm side, out bool concaveSide)
        {
            concaveSide = false;
            var t = GetEdge(side.Edge).Interval.Midpoint;
            if (!TryGetEdgeUseBinormal(side.Outgoing, t, side.OutgoingSide, out var a, projectWhenTrimMissing: true) ||
                !TryGetEdgeUseBinormal(side.Incoming, t, side.IncomingSide, out var b, projectWhenTrimMissing: true))
                return false;
            const double limit = 2 * Math.PI / 180;
            var angle = a.FaceNormal.AngleTo(b.FaceNormal);
            if (Math.Min(angle, Math.PI-angle) >= limit)
                return true;
            if (!CornerDirections(first, side.Outgoing.Face, out var bin1, out var tangent1) ||
                !CornerDirections(second, side.Outgoing.Face, out var bin2, out var tangent2))
                return false;
            concaveSide = bin1.Dot(tangent2) < -limit && bin2.Dot(tangent1) < -limit;
            return true;
        }

        bool CornerDirections(FourEdgeArm arm, BrepFaceId sideFace, out Vector3d binormal, out Vector3d tangent)
        {
            binormal = tangent = default;
            var radial = arm.Incoming.Face == sideFace;
            var edge = GetEdge(arm.Edge);
            if (!TryGetEdgeUseBinormal(radial ? arm.Incoming : arm.Outgoing,
                edge.StartVertex == vertex ? edge.Interval.Min : edge.Interval.Max, radial ? arm.IncomingSide : arm.OutgoingSide,
                out var frame, projectWhenTrimMissing: true) || !frame.Tangent.TryNormalizeDirection(out tangent))
                return false;
            binormal = frame.Binormal;
            if (radial)
                tangent = tangent.Scale(-1);
            return true;
        }
    }

    private bool TryReadFourEdgeArm(BrepEdgeId id, BrepVertexId vertex, out FourEdgeArm arm)
    {
        arm = default;
        var edge = GetEdge(id);
        if ((edge.StartVertex == vertex) == (edge.EndVertex == vertex) ||
            GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
            !TryReadRadialFaceSides(a.Face, b.Face, out var sideA, out var sideB, requireMaterial: true))
            return false;
        var leavesA = ReadEndpoint(id, a.IsUpper ^ sideA.IsReversed) == vertex;
        var leavesB = ReadEndpoint(id, b.IsUpper ^ sideB.IsReversed) == vertex;
        if (leavesA == leavesB)
            return false;
        arm = leavesA ? new(id, a, sideA, b, sideB) : new(id, b, sideB, a, sideA);
        return true;
    }
}
