// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts proto_edge_split and edge_definition_split in topology/proto_topology/p3.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    internal (ProtoVertexId Vertex, ProtoEdgeId UpperEdge)? SplitEdge(ProtoEdgeId id, double parameter,
        CancellationToken cancellationToken = default)
    {
        if (PrepareSplit(GetEdge(id), parameter, cancellationToken) is not { } split)
            return null;
        return ApplySplit(id, split, cancellationToken);
    }

    private static EdgeSplit? PrepareSplit(ProtoEdge edge, double parameter, CancellationToken cancellationToken, double definitionEndFactor = 10)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsInterior(edge.Interval, parameter) || ReadEnds(edge.Guide) is not { } ends)
            return null;
        var point = edge.Curve.Evaluate(parameter);
        if (!point.IsFinite || point.OffsetFrom(ends.Start).Length < edge.Tolerance ||
            point.OffsetFrom(ends.End).Length < edge.Tolerance)
            return null;

        var lower = new List<ProtoEdgeCurve>(edge.OtherCurves.Length + 1);
        var upper = new List<ProtoEdgeCurve>(edge.OtherCurves.Length + 1);
        var vertices = new List<ProtoVertexDefinition>();
        Partition(edge.PrimaryCurve);
        foreach (var definition in edge.OtherCurves.Span)
            Partition(definition);
        if (upper.Count == 0)
            return null;

        var lowerEdge = edge with { Interval = new(edge.Interval.Min, parameter), IsSplitPart = true };
        var upperEdge = edge with { Interval = new(parameter, edge.Interval.Max), IsSplitPart = true };
        return new(point, lowerEdge.WithDefinitions(lower), upperEdge.WithDefinitions(upper), vertices);

        void Partition(ProtoEdgeCurve definition)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (SplitDefinition(edge, definition, parameter, point, definitionEndFactor) is not { } split)
            {
                lower.Add(definition);
                return;
            }
            lower.Add(split.Lower);
            upper.Add(split.Upper);
            vertices.Add(split.Vertex);
        }
    }

    private static (ProtoEdgeCurve Lower, ProtoEdgeCurve Upper, ProtoVertexDefinition Vertex)? SplitDefinition(
        ProtoEdge edge, ProtoEdgeCurve definition, double parameter, Point3d point, double definitionEndFactor)
    {
        var tolerance = definition.Definition?.Tolerance ?? edge.Tolerance;
        var at = ReferenceEquals(edge.Curve, definition.Curve) && !definition.IsReversed
            ? parameter : ReadInteriorDrop(definition.Curve, definition.Interval, point, Math.Max(edge.Tolerance, tolerance));
        if (at is not { } t || !IsInterior(definition.Interval, t) || ReadEnds(definition) is not { } ends)
            return null;
        var position = definition.Curve.Evaluate(t);
        if (!position.IsFinite || position.OffsetFrom(ends.Start).Length < definitionEndFactor * tolerance ||
            position.OffsetFrom(ends.End).Length < definitionEndFactor * tolerance)
            return null;

        var sources = definition.Definition?.Sources;
        if (RepositionDefinition(new(position, tolerance, sources?.First, sources?.Second), position, tolerance) is not { } vertex)
            return null;
        var first = definition with { Interval = new(definition.Interval.Min, t) };
        var second = definition with { Interval = new(t, definition.Interval.Max) };
        return definition.IsReversed ? (second, first, vertex) : (first, second, vertex);
    }

    private (ProtoVertexId Vertex, ProtoEdgeId UpperEdge) ApplySplit(ProtoEdgeId id, EdgeSplit split,
        CancellationToken cancellationToken = default)
    {
        var vertex = FindVertex(split.Position, _contactTolerance, cancellationToken: cancellationToken)
            ?? AddVertex(split.Position, _contactTolerance);
        var splitVertex = RequireVertex(vertex);
        int? definitionIndex = null;
        foreach (var definition in split.VertexDefinitions)
        {
            var found = splitVertex.Definitions.FindIndex(known => IsSameSplitDefinition(known, definition));
            if (found < 0)
            {
                found = splitVertex.Definitions.Count;
                AddDefinition(vertex, definition);
            }
            definitionIndex ??= found;
        }

        return (vertex, ReplaceSplitEdge(id, split, vertex, definitionIndex));
    }

    private ProtoEdgeId ReplaceSplitEdge(ProtoEdgeId id, EdgeSplit split, ProtoVertexId vertex, int? definitionIndex)
    {
        var previous = GetEdge(id);
        if (previous.End is { } oldEnd)
            RequireVertex(oldEnd).Edges.Remove(id);
        _edges[id.Index] = split.Lower with
        {
            Start = previous.Start, StartDefinition = previous.StartDefinition, End = vertex, EndDefinition = definitionIndex,
        };
        RequireVertex(vertex).Edges.Add(id);
        var upper = AddEdge(split.Upper with
        {
            Start = vertex, StartDefinition = definitionIndex, End = previous.End, EndDefinition = previous.EndDefinition,
        });
        CopyCoincidentFaces(id, upper);
        return upper;
    }

    private static bool IsInterior(ParameterInterval interval, double parameter) =>
        interval.Min + InteriorParameterMargin < parameter && parameter < interval.Max - InteriorParameterMargin;

    private static bool IsSameSplitDefinition(ProtoVertexDefinition known, ProtoVertexDefinition candidate) =>
        candidate.First is { } first && candidate.Second is { } second
            ? known.First is { } a && known.Second is { } b && first.HasSameEntity(a) && second.HasSameEntity(b)
            : known.First is null && known.Second is null && known.Position == candidate.Position;

    private sealed record EdgeSplit(Point3d Position, ProtoEdge Lower, ProtoEdge Upper,
        List<ProtoVertexDefinition> VertexDefinitions);
}
