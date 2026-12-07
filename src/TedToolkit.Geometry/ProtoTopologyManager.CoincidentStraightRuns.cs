// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the certified straight interval in intersect/curve_class/p3.rs and p7.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private static (HashSet<BrepEdgeId>? First, HashSet<BrepEdgeId>? Second) PrepareCoincidentStraightRuns(FacePairOperand first,
        FacePairOperand second, PlanarSurface3d firstPlane, PlanarSurface3d secondPlane,
        HashSet<(BrepEdgeId First, BrepEdgeId Second)> pairs, List<(PreparedFaceIntersection Section, bool Coincident)> sections,
        CancellationToken cancellationToken)
    {
        var firstEdges = first.Body.GetFaceEdgeIds(first.Id).ToHashSet();
        var secondEdges = second.Body.GetFaceEdgeIds(second.Id).ToHashSet();
        var matches = pairs.Where(pair => firstEdges.Contains(pair.First) && secondEdges.Contains(pair.Second))
            .OrderBy(pair => pair.First.Index).ThenBy(pair => pair.Second.Index).ToArray();
        if (matches.Length == 0)
            return default;
        var countsA = matches.CountBy(pair => pair.First).ToDictionary();
        var countsB = matches.CountBy(pair => pair.Second).ToDictionary();
        var coveredA = new HashSet<BrepEdgeId>();
        var coveredB = new HashSet<BrepEdgeId>();
        foreach (var (a, b) in matches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (countsA[a] != 1 || countsB[b] != 1 ||
                PrepareCoincidentStraightRun(first, second, firstPlane, secondPlane, a, b) is not { } prepared)
                continue;
            coveredA.Add(a);
            coveredB.Add(b);
            sections.Add((prepared, true));
        }
        return (coveredA, coveredB);
    }

    private static PreparedFaceIntersection? PrepareCoincidentStraightRun(FacePairOperand first, FacePairOperand second,
        PlanarSurface3d firstPlane, PlanarSurface3d secondPlane, BrepEdgeId a, BrepEdgeId b)
    {
        var left = first.Body.GetEdge(a);
        var right = second.Body.GetEdge(b);
        if (left.StartVertex is not { } v0 || left.EndVertex is not { } v1 ||
            right.StartVertex is not { } w0 || right.EndVertex is not { } w1 ||
            !TryReadLineSpan(left, out var p0, out var p1) || !TryReadLineSpan(right, out var q0, out var q1))
            return null;
        var limit = left.Tolerance + right.Tolerance;
        if (!StraightRunOnLine(p0, p1, q0, q1, limit) || !StraightRunOnLine(q0, q1, p0, p1, limit))
            return null;

        var reversed = p0.OffsetFrom(q0).Length > p0.OffsetFrom(q1).Length;
        if (reversed)
            (w0, w1) = (w1, w0);
        var firstStart = VertexContact(first, v0);
        var firstEnd = VertexContact(first, v1);
        var secondStart = VertexContact(second, w0);
        var secondEnd = VertexContact(second, w1);
        if (!WithinVertexZones(firstStart, secondStart) || !WithinVertexZones(firstEnd, secondEnd))
            return null;

        var guide = new LineSegment3d(p0, p1);
        var interval = new ParameterInterval(0, 1);
        if (SurfaceParameterCurves.OnPlane(firstPlane, guide, interval) is not { } trimA ||
            SurfaceParameterCurves.OnPlane(secondPlane, guide, interval) is not { } trimB)
            return null;
        var begin = new FaceIntersectionStation(0, SplineKnotSide.Right);
        var end = new FaceIntersectionStation(1, SplineKnotSide.Right);
        var contacts = new Dictionary<FaceIntersectionStation, PreparedFaceContact>
        {
            [begin] = new(p0, new(firstStart, secondStart)),
            [end] = new(p1, new(firstEnd, secondEnd)),
        };
        var sources = new ProtoEdgeSources(EdgeContact(first, a, left), EdgeContact(second, b, right));
        return new(guide, trimA, trimB, contacts, [new(interval, begin, end, sources)]);

        static ProtoBoundaryContact VertexContact(FacePairOperand face, BrepVertexId id)
        {
            var vertex = face.Body.GetVertex(id);
            return new(face.Body, new(vertex.Point, 0, vertex: id, face: face.Id), SourceTolerance: vertex.Tolerance);
        }

        static bool WithinVertexZones(ProtoBoundaryContact a, ProtoBoundaryContact b) =>
            a.Witness.Point.OffsetFrom(b.Witness.Point).Length <= a.Vertex!.Value.Tolerance + b.Vertex!.Value.Tolerance;

        static ProtoBoundaryContact EdgeContact(FacePairOperand face, BrepEdgeId id, BrepEdge edge)
        {
            var t = edge.Interval.Midpoint;
            return new(face.Body, new(edge.Curve.Evaluate(t), 0, edge: id, edgeParameter: t, face: face.Id),
                SourceTolerance: edge.Tolerance);
        }
    }
}
