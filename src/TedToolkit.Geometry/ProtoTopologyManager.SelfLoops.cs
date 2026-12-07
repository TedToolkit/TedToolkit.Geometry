// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the self-loop branches of resolve_proto_edge in SolidCore topology/proto_topology/p2.rs.

namespace TedToolkit.Geometry;

internal enum ProtoLoopResolutionKind
{
    Retained,
    Discarded,
    Absorbed,
    Split,
    Refused,
}

internal readonly record struct ProtoLoopResolution(ProtoLoopResolutionKind Kind, ReadOnlyMemory<ProtoEdgeId> Segments = default);

internal sealed partial class ProtoTopologyManager
{
    private const double InteriorParameterMargin = 1e-12;

    internal bool HasAbsorbedSelfLoop(ProtoVertexId vertex) => RequireVertex(vertex).AbsorbedCurves.Count > 0;

    internal ProtoLoopResolution ResolveSelfLoop(ProtoEdgeId id, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var edge = GetEdge(id);
        if (edge.Start is not { } owner || edge.End != owner)
            return new(ProtoLoopResolutionKind.Retained);
        var vertex = RequireVertex(owner);
        var first = edge.Guide;
        if (ReadEnds(first) is not { } ends || ApproximateLoopLength(first, ends) is not { } length)
            return new(ProtoLoopResolutionKind.Refused);
        var start = edge.StartDefinition ?? ReadClosestDefinition(vertex, ends.Start);
        var end = edge.EndDefinition ?? ReadClosestDefinition(vertex, ends.End);
        var pieces = new ProtoEdgeCurve[edge.OtherCurves.Length + 1];
        pieces[0] = edge.PrimaryCurve;
        edge.OtherCurves.Span.CopyTo(pieces.AsSpan(1));
        var hull = new List<RoundedVector3d>();

        // Capture distance is a search radius. The definition's own tolerance must cover every curve.
        if (start == end && start is { } same && AllPiecesInside(pieces, vertex.Definitions[same], null, hull, cancellationToken))
        {
            if (vertex.AbsorbedCurves.TryGetValue(same, out var held))
                held.AddRange(hull);
            else
                vertex.AbsorbedCurves.Add(same, hull);
            RemoveEdge(id);
            return new(ProtoLoopResolutionKind.Absorbed);
        }

        var lengthLimit = 2 * edge.Tolerance;
        if (length < lengthLimit)
        {
            RemoveEdge(id);
            return new(ProtoLoopResolutionKind.Discarded);
        }

        if (start is { } a && end is { } b && a != b)
            return SplitAtCapturedDefinitions(id, edge, vertex, a, b, ends, cancellationToken);
        if (!(ends.End.OffsetFrom(ends.Start).Length > lengthLimit))
            return new(ProtoLoopResolutionKind.Retained);
        if (start is not { } original)
            return new(ProtoLoopResolutionKind.Refused);

        var definition = vertex.Definitions[original];
        if (definition.First?.Witness.Vertex is not null || definition.Second?.Witness.Vertex is not null)
        {
            if (!AllPiecesInside(pieces, definition, edge.Tolerance, null, cancellationToken))
                return new(ProtoLoopResolutionKind.Refused);
            RemoveEdge(id);
            return new(ProtoLoopResolutionKind.Discarded);
        }

        // Both physical ends must retain a definition. Resolve their locations before modifying either.
        var newTolerance = Math.Max(edge.Tolerance, _contactTolerance);
        var cover = CoverDefinition(vertex, original, ends.Start);
        if (cover is not { } grown ||
            GrowthReaches(ends.Start, definition.Tolerance, grown, ends.End, newTolerance) ||
            GrowthReachesAnother(owner, original, ends.Start, definition.Tolerance, grown, cancellationToken) ||
            RepositionDefinition(definition, ends.Start, grown) is not { } firstDefinition ||
            RepositionDefinition(definition, ends.End, newTolerance) is not { } secondDefinition)
            return new(ProtoLoopResolutionKind.Refused);

        var last = vertex.Definitions.Count;
        vertex.Definitions[original] = firstDefinition;
        vertex.Definitions.Add(secondDefinition);
        _edges[id.Index] = edge with { StartDefinition = original, EndDefinition = last };
        return new(ProtoLoopResolutionKind.Split, new[] { id });
    }

    private ProtoLoopResolution SplitAtCapturedDefinitions(ProtoEdgeId id, ProtoEdge edge, Vertex vertex, int start, int end,
        (Point3d Start, Point3d End) ends, CancellationToken cancellationToken)
    {
        var cuts = new List<(double Parameter, int Definition)> { (edge.Interval.Min, start), (edge.Interval.Max, end) };
        for (var i = 0; i < vertex.Definitions.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == start || i == end)
                continue;
            var definition = vertex.Definitions[i];
            var tolerance = Math.Max(edge.Tolerance, definition.Tolerance);
            if (definition.Position.OffsetFrom(ends.Start).Length <= 2 * tolerance ||
                definition.Position.OffsetFrom(ends.End).Length <= 2 * tolerance ||
                ReadInteriorDrop(edge.Curve, edge.Interval, definition.Position, tolerance) is not { } parameter)
                continue;
            cuts.Add((parameter, i));
        }
        cuts.Sort(static (a, b) =>
        {
            var order = a.Parameter.CompareTo(b.Parameter);
            return order != 0 ? order : a.Definition.CompareTo(b.Definition);
        });
        for (var i = cuts.Count - 2; i > 0; i--)
            if (cuts[i].Parameter - cuts[i - 1].Parameter <= InteriorParameterMargin)
                cuts.RemoveAt(i);
        if (cuts.Count == 2)
        {
            _edges[id.Index] = edge with { StartDefinition = start, EndDefinition = end };
            return new(ProtoLoopResolutionKind.Retained);
        }

        var pieces = new ProtoEdgeCurve[cuts.Count - 1][];
        for (var i = 0; i < pieces.Length; i++)
            pieces[i] = new ProtoEdgeCurve[edge.OtherCurves.Length + 1];
        for (var j = 0; j <= edge.OtherCurves.Length; j++)
        {
            var source = j == 0 ? edge.PrimaryCurve : edge.OtherCurves.Span[j - 1];
            var current = source.IsReversed ? source.Interval.Max : source.Interval.Min;
            for (var i = 1; i < cuts.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var definition = vertex.Definitions[cuts[i].Definition];
                var tolerance = Math.Max(edge.Tolerance, definition.Tolerance);
                var next = i == cuts.Count - 1
                    ? (source.IsReversed ? source.Interval.Min : source.Interval.Max)
                    : j == 0 && !edge.PrimaryGeometry.HasValue ? cuts[i].Parameter
                    : ReadInteriorDrop(source.Curve, source.Interval, edge.Curve.Evaluate(cuts[i].Parameter), tolerance);
                if (next is not { } parameter || (source.IsReversed ? parameter >= current : parameter <= current))
                    return new(ProtoLoopResolutionKind.Refused);
                pieces[i - 1][j] = source with { Interval = new(current, parameter) };
                current = parameter;
            }
        }

        var ids = new ProtoEdgeId[pieces.Length];
        for (var i = 0; i < pieces.Length; i++)
        {
            var portion = edge with
            {
                Interval = new(cuts[i].Parameter, cuts[i + 1].Parameter),
                StartDefinition = cuts[i].Definition, EndDefinition = cuts[i + 1].Definition,
            };
            portion = portion.WithDefinitions(pieces[i]);
            if (i == 0)
            {
                ids[i] = id;
                _edges[id.Index] = portion;
            }
            else
            {
                ids[i] = AddEdge(portion);
                CopyEdgeRelationships(id, ids[i]);
            }
        }
        return new(ProtoLoopResolutionKind.Split, ids);
    }

    private static int? ReadClosestDefinition(Vertex vertex, Point3d point)
    {
        int? nearest = null;
        var distance = double.PositiveInfinity;
        for (var i = 0; i < vertex.Definitions.Count; i++)
        {
            var next = vertex.Definitions[i].Position.OffsetFrom(point).Length;
            if (next < distance)
            {
                nearest = i;
                distance = next;
            }
        }
        return nearest;
    }

    private static bool AllPiecesInside(ReadOnlySpan<ProtoEdgeCurve> pieces, ProtoVertexDefinition definition, double? edgeTolerance,
        List<RoundedVector3d>? combinedHull, CancellationToken cancellationToken)
    {
        var center = new RoundedVector3d(definition.Position);
        foreach (var piece in pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var radius = definition.Tolerance;
            if (edgeTolerance is { } extra)
            {
                if (ReadEnds(piece) is not { } ends)
                    return false;
                radius += extra + Math.Max(ends.Start.OffsetFrom(definition.Position).Length, ends.End.OffsetFrom(definition.Position).Length);
            }
            if (!double.IsFinite(radius) || !CertifiedCurveSegments.TryReadProfile(piece.Curve, piece.Interval, out var nets))
                return false;
            foreach (var net in nets)
                foreach (var control in net)
                {
                    var point = control.Project();
                    if (!point.IsFinite || !(UpperDistance(center, point) <= radius))
                        return false;
                    combinedHull?.Add(point);
                }
        }
        return true;
    }

    private static double? CoverDefinition(Vertex vertex, int index, Point3d position)
    {
        var radius = vertex.Definitions[index].Tolerance;
        if (!vertex.AbsorbedCurves.TryGetValue(index, out var hull))
            return radius;
        var center = new RoundedVector3d(position);
        foreach (var point in hull)
        {
            var distance = UpperDistance(center, point);
            if (!double.IsFinite(distance))
                return null;
            radius = Math.Max(radius, distance);
        }
        return radius;
    }

    private static double UpperDistance(RoundedVector3d center, RoundedVector3d point) =>
        point == center && center.IsPoint ? 0 : (point - center).Length().High;

    private bool GrowthReachesAnother(ProtoVertexId owner, int index, Point3d position, double before, double after,
        CancellationToken cancellationToken)
    {
        if (after <= before)
            return false;
        foreach (var id in _activeVertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var definitions = RequireVertex(id).Definitions;
            for (var i = 0; i < definitions.Count; i++)
                if ((id != owner || i != index) && GrowthReaches(position, before, after, definitions[i].Position, definitions[i].Tolerance))
                    return true;
        }
        return false;
    }

    private static bool GrowthReaches(Point3d position, double before, double after, Point3d other, double tolerance)
    {
        if (!(after > before))
            return false;
        var distance = (new RoundedVector3d(position) - new RoundedVector3d(other)).Length().Low;
        return ((RoundedInterval)before + tolerance).High < distance && distance <= ((RoundedInterval)after + tolerance).High;
    }

    private static ProtoVertexDefinition? RepositionDefinition(ProtoVertexDefinition definition, Point3d point, double tolerance)
    {
        if (!TryReproject(definition.First, point, out var first) || !TryReproject(definition.Second, point, out var second))
            return null;
        return new(point, tolerance, first, second);
    }

    private static bool TryReproject(ProtoBoundaryContact? source, Point3d point, out ProtoBoundaryContact? result)
    {
        result = null;
        if (source is not { } contact)
            return true;
        if (contact.Witness.Edge is { } edgeId && contact.Body.ClosestPointOnEdge(edgeId, point, 0) is { } edgePoint)
            result = contact with { Witness = edgePoint };
        else if (contact.IsOnFace && contact.Witness.Face is { } faceId)
        {
            var face = contact.Body.GetFace(faceId);
            if (Brep.TryProjectFaceSupport(face, point, face.FirstSideIsReversed, contact.Witness.SurfaceParameters, out var foot, out _))
                result = contact with { Witness = new(foot.Point, foot.Point.OffsetFrom(point).Length, face: faceId,
                    surfaceParameters: foot.Parameters) };
        }
        return result.HasValue;
    }

    private static double? ReadInteriorDrop(ICurve3d curve, ParameterInterval interval, Point3d point, double tolerance)
    {
        try
        {
            if (curve.DropPoint(point, new(DistanceTolerance: tolerance), interval).Solution is { } hit &&
                hit.Distance <= tolerance && interval.Min + InteriorParameterMargin < hit.Parameters.Min &&
                hit.Parameters.Min < interval.Max - InteriorParameterMargin)
                return hit.Parameters.Min;
            return null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (Point3d Start, Point3d End)? ReadEnds(ProtoEdgeCurve source)
    {
        var start = source.Curve.Evaluate(source.Interval.Min);
        var end = source.Curve.Evaluate(source.Interval.Max, SplineKnotSide.Left);
        return start.IsFinite && end.IsFinite ? (start, end) : null;
    }

    private static double? ApproximateLoopLength(ProtoEdgeCurve source, (Point3d Start, Point3d End) ends)
    {
        try
        {
            var length = source.Curve is Line3d or LineSegment3d
                ? ends.End.OffsetFrom(ends.Start).Length
                : CurveLength.MeasureChords(source.Interval, 5, source.Curve.Evaluate, SplineKnotSide.Left);
            return double.IsFinite(length) ? length : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }
}
