// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts skipped section accounting in topology/proto_topology/p2.rs and boolean/topology_intersector/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static void CheckOmittedSectionClearance(List<BrepVertex> vertices, List<BrepEdge> edges, HashSet<BrepVertexId> affected,
        CancellationToken cancellationToken)
    {
        foreach (var edge in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                !affected.Contains(start) && !affected.Contains(end))
                continue;
            var a = vertices[start.Index];
            var b = vertices[end.Index];
            var apart = (new RoundedVector3d(a.Point) - new RoundedVector3d(b.Point)).Length().Low;
            var reach = ((RoundedInterval)a.Tolerance + b.Tolerance).High;
            if (!(reach < apart))
                throw new InvalidOperationException("An absorbed section's vertex tolerance reaches the opposite end of a retained edge.");
        }
    }

    private static Dictionary<int, int> ReadOmittedSectionAnchors(Brep first, Brep second,
        IReadOnlyDictionary<(bool Other, BrepEdgeId Edge), ProtoOmittedSection> sections)
    {
        var anchors = new Dictionary<int, int>();
        var offset = first.Vertices.Length;
        foreach (var (key, contact) in sections)
        {
            var edge = (key.Other ? second : first).GetEdge(key.Edge);
            var sideOffset = key.Other ? offset : 0;
            var target = contact.Vertex.Index + (key.Other ? 0 : offset);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !Record(target) || !Record(sideOffset + start.Index) || !Record(sideOffset + end.Index))
                throw new InvalidOperationException("A skipped section must have one unambiguous corresponding vertex.");

            bool Record(int index) => anchors.TryAdd(index, target) || anchors[index] == target;
        }
        return anchors;
    }

    private static Dictionary<(bool Other, BrepEdgeId Edge), ProtoOmittedSection> ReadOmittedPerimeterSections(
        BooleanFaceClassification classified, BrepEdgeId[] firstPerimeter, BrepEdgeId[] secondPerimeter,
        CancellationToken cancellationToken)
    {
        var dropped = new Dictionary<(bool, BrepEdgeId), ProtoOmittedSection>();
        Read(classified.First.Imprint, classified.Second.Imprint, secondPerimeter, other: true);
        Read(classified.Second.Imprint, classified.First.Imprint, firstPerimeter, other: false);
        return dropped;

        void Read(ProtoFaceSectionImprint one, ProtoFaceSectionImprint mate, BrepEdgeId[] perimeter, bool other)
        {
            if (one.OmittedSections is not { } omitted)
                return;
            foreach (var (key, contact) in omitted)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (key.IsSecond == other || !mate.Edges.TryGetValue((key.Edge, other), out var edge) ||
                    Array.IndexOf(perimeter, edge) < 0)
                    continue;
                var original = mate.Body.GetEdge(edge);
                if (original.Curve is not (Line3d or LineSegment3d) || original.StartVertex == original.EndVertex ||
                    !ClearanceSearch.TryGetCurveBounds(original.Curve, original.Interval, out var extent) ||
                    ClearanceSearch.UpperDistance(extent, new(one.Body.GetVertex(contact.Vertex).Point)) > contact.CaptureTolerance)
                    continue;
                if (!dropped.TryAdd((other, edge), contact) && dropped[(other, edge)] != contact)
                    throw new InvalidOperationException("A skipped Boolean edge has incompatible corresponding vertices.");
            }
        }
    }
}
