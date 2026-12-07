// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the selected runs of blend/blend_refusal.rs::chains_among and
// the coplanar support cleanup in blend/fillet_executive/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record OpenRoundGuides(Brep Body, BrepEdgeId[] Edges, int[] InputToGuide, bool[] IsChain);

    internal OpenRoundGuides? JoinSelectedRoundGuides(BrepEdgeId[] selected, CancellationToken cancellationToken)
    {
        var ends = new Dictionary<BrepVertexId, List<int>>();
        var unique = new HashSet<BrepEdgeId>();
        for (var i = 0; i < selected.Length; i++)
        {
            var edge = GetEdge(selected[i]);
            if (!unique.Add(selected[i]) || edge.StartVertex is not { } start ||
                edge.EndVertex is not { } end || start == end)
                return null;
            Add(start, i);
            Add(end, i);
        }

        var joints = new List<(BrepVertexId Vertex, int First, int Second)>();
        foreach (var (vertex, members) in ends)
        {
            if (members.Count > 2)
                return null;
            if (members.Count == 2)
                joints.Add((vertex, members[0], members[1]));
        }

        var working = this;
        var current = (BrepEdgeId[])selected.Clone();
        var unprotected = new HashSet<BrepEdgeId>();
        for (var i = 0; i < joints.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (joint, a, b) = joints[i];
            if (!working.IsSelectedRoundContinuation(joint, current[a], current[b]))
                return null;
            // Coplanar partitions do not change the round's offset section. Remove just the
            // supporting seams at this joint, retaining every selected guide through the edit.
            while (true)
            {
                joint = joints[i].Vertex;
                if (!working.TryReadSelectedRoundSupportSeam(joint, current[a], current[b], out var boundary))
                    return null;
                if (boundary is not { } seam)
                    break;
                var edge = working.GetEdge(seam);
                var opposite = edge.StartVertex == joint ? edge.EndVertex : edge.StartVertex;
                if (working.TryRemoveFaceBoundary(seam, new(current), [], cancellationToken) is not
                        { MergeFaces: not null } supportEdit || !Adopt(supportEdit, i))
                    return null;
                if (opposite is { } end && supportEdit.Vertices.TryGetValue(end, out var remaining) &&
                    working.TryJoinAtVertex(remaining, new(current), joinPlanarSplineEdges: false, cancellationToken) is { } cleanup &&
                    !Adopt(cleanup, i))
                    return null;
            }
            if (working.TryJoinAtVertex(joint, unprotected, joinPlanarSplineEdges: false, cancellationToken) is not
                    { MergeEdges: not null } edit || !Adopt(edit, i + 1))
                return null;
        }

        var guides = new List<BrepEdgeId>();
        var indexByEdge = new Dictionary<BrepEdgeId, int>();
        var inputToGuide = new int[current.Length];
        var counts = new List<int>();
        for (var i = 0; i < current.Length; i++)
        {
            var edge = current[i];
            if (!indexByEdge.TryGetValue(edge, out var index))
            {
                index = guides.Count;
                guides.Add(edge);
                indexByEdge.Add(edge, index);
                counts.Add(0);
            }
            counts[index]++;
            inputToGuide[i] = index;
        }
        return new(working, [.. guides], inputToGuide, counts.Select(count => count > 1).ToArray());

        bool Adopt(RedundantTopologyEdit edit, int firstLiveJoint)
        {
            if (!edit.HasExactLineage)
                return false;
            for (var j = 0; j < current.Length; j++)
            {
                var previous = current[j];
                if (edit.MergeEdges is { } merge && previous == merge.Source)
                    previous = merge.Target;
                if (!edit.Edges.TryGetValue(previous, out current[j]))
                    return false;
            }
            for (var j = firstLiveJoint; j < joints.Count; j++)
            {
                var next = joints[j];
                if (!edit.Vertices.TryGetValue(next.Vertex, out var mapped))
                    return false;
                joints[j] = (mapped, next.First, next.Second);
            }
            working = edit.Body;
            return true;
        }

        void Add(BrepVertexId vertex, int member)
        {
            if (!ends.TryGetValue(vertex, out var members))
                ends.Add(vertex, members = []);
            members.Add(member);
        }
    }

    private bool IsSelectedRoundContinuation(BrepVertexId joint, BrepEdgeId first, BrepEdgeId second,
        double angleToleranceRadians = BatchRolloverTangency)
    {
        if (first == second)
            return false;
        try
        {
            // The outgoing tangents of a continuation point in opposite directions at the joint.
            return ReadOutward(GetEdge(first), out var a) && ReadOutward(GetEdge(second), out var b) &&
                a.Dot(b) <= -Math.Cos(angleToleranceRadians);
        }
        catch (ArithmeticException)
        {
            return false;
        }

        bool ReadOutward(BrepEdge edge, out Vector3d tangent)
        {
            tangent = default;
            if (edge.StartVertex == joint)
                return edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right).FirstDerivative.TryNormalizeDirection(out tangent);
            return edge.EndVertex == joint &&
                edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left).FirstDerivative.Scale(-1).TryNormalizeDirection(out tangent);
        }
    }

    private bool TryReadSelectedRoundSupportSeam(BrepVertexId joint, BrepEdgeId first, BrepEdgeId second,
        out BrepEdgeId? seam)
    {
        seam = null;
        var left = GetRadialEdgeUses(first);
        var right = GetRadialEdgeUses(second);
        if (left.Length != 2 || right.Length != 2 || left[0].Face == left[1].Face || right[0].Face == right[1].Face)
            return false;
        return Pair(left[0].Face, right[0].Face, left[1].Face, right[1].Face, out seam) ||
            Pair(left[0].Face, right[1].Face, left[1].Face, right[0].Face, out seam);

        bool Pair(BrepFaceId a, BrepFaceId b, BrepFaceId c, BrepFaceId d, out BrepEdgeId? next)
        {
            next = null;
            if (!Match(a, b, out var firstSeam) || !Match(c, d, out var secondSeam))
                return false;
            next = firstSeam ?? secondSeam;
            return true;
        }

        bool Match(BrepFaceId a, BrepFaceId b, out BrepEdgeId? match)
        {
            match = null;
            if (a == b)
                return true;
            foreach (var id in GetFaceEdgeIds(a))
            {
                if (id == first || id == second)
                    continue;
                var edge = GetEdge(id);
                if (edge.StartVertex != joint && edge.EndVertex != joint)
                    continue;
                var uses = GetRadialEdgeUses(id);
                if (uses.Length != 2 || !((uses[0].Face == a && uses[1].Face == b) ||
                                          (uses[0].Face == b && uses[1].Face == a)) ||
                    ReadCommonPlane(GetFace(a), GetFace(b), uses[0].IsUpper == uses[1].IsUpper) is null)
                    continue;
                if (match.HasValue)
                    return false;
                match = id;
            }
            return match.HasValue;
        }
    }
}
