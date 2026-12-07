// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts proto_vertex_final_vertex and are_connected in topology/proto_topology/p1/proto.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    internal BrepVertexId? SelectSectionVertex(ProtoVertexId id, ProtoEdgeCurve geometry, bool atStart,
        ProtoBoundaryContact source, bool isSecond, ProtoVertexImprint? imprint)
    {
        var body = imprint?.Body ?? source.Body;
        var definitions = GetDefinitions(id);
        BrepVertexId? best = null;
        Point3d? endpoint = null;
        var distance = double.PositiveInfinity;
        for (var i = 0; i < definitions.Length; i++)
        {
            var definition = definitions[i];
            var contact = isSecond ? definition.Second : definition.First;
            if (ReadMaterializedVertex(id, i, contact, source.Body, isSecond, imprint) is not { } candidate ||
                candidate == best || !IsIncident(candidate))
                continue;
            if (best is null)
            {
                best = candidate;
                continue;
            }

            endpoint ??= geometry.Curve.Evaluate(atStart ? geometry.Interval.Min : geometry.Interval.Max,
                atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
            if (double.IsPositiveInfinity(distance))
                distance = body.GetVertex(best.Value).Point.OffsetFrom(endpoint.Value).Length;
            var gap = body.GetVertex(candidate).Point.OffsetFrom(endpoint.Value).Length;
            if (gap < distance)
            {
                best = candidate;
                distance = gap;
            }
        }
        return best;

        bool IsIncident(BrepVertexId candidate)
        {
            if (source.Witness.Vertex is { } fixedVertex)
                return candidate == fixedVertex;
            if (source.Witness.Edge is { } original)
            {
                if (imprint?.EdgePieces.TryGetValue(original, out var pieces) == true)
                {
                    foreach (var piece in pieces)
                        if (IsEdgeEnd(piece, candidate, source.Witness.EdgeParameter))
                            return true;
                    return false;
                }
                return IsEdgeEnd(original, candidate, source.Witness.EdgeParameter);
            }
            return source.Witness.Face is { } face && body.HasVertexUse(face, candidate);
        }

        bool IsEdgeEnd(BrepEdgeId edgeId, BrepVertexId candidate, double? station)
        {
            var edge = body.GetEdge(edgeId);
            return (edge.StartVertex == candidate || edge.EndVertex == candidate) &&
                (station is null || edge.Interval.Contains(station.Value));
        }
    }

    private static BrepVertexId? ReadMaterializedVertex(ProtoVertexId id, int definition, ProtoBoundaryContact? contact,
        Brep source, bool isSecond, ProtoVertexImprint? imprint)
    {
        if (contact is not { } hit || !ReferenceEquals(hit.Body, source))
            return null;
        if (imprint is null)
            return hit.Witness.Vertex;
        return imprint.Vertices.TryGetValue(new(id, definition, isSecond), out var vertex) ? vertex : null;
    }
}
