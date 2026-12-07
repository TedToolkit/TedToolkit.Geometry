// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts crossing_region and the contact-region branch of find_or_create_proto_vertex in topology/proto_topology/p3.rs.

namespace TedToolkit.Geometry;

internal readonly record struct ProtoBoundaryContact(Brep Body, BrepClosestPoint Witness, bool RunsAlongSeam = false,
    double? SourceTolerance = null)
{
    internal bool KeepImprintStation { get; init; }

    internal BrepVertex? Vertex => Witness.Vertex is { } id ? Body.GetVertex(id) : null;
    internal bool IsOnFace => Witness.Vertex is null && Witness.Edge is null && Witness.Face.HasValue;

    internal bool HasSameEntity(ProtoBoundaryContact other)
    {
        if (!ReferenceEquals(Body, other.Body))
            return false;
        if (Witness.Vertex.HasValue || other.Witness.Vertex.HasValue)
            return Witness.Vertex == other.Witness.Vertex;
        if (Witness.Edge.HasValue || other.Witness.Edge.HasValue)
            return Witness.Edge == other.Witness.Edge;
        return Witness.Face.HasValue && Witness.Face == other.Witness.Face;
    }

    internal (ICurve3d Curve, double Parameter)? ReadEdge() =>
        Witness.Vertex is null && Witness.Edge is { } edge && Witness.EdgeParameter is { } parameter
            ? (Body.GetEdge(edge).Curve, parameter) : null;
}

internal sealed partial class ProtoTopologyManager
{
    internal (ProtoVertexId Vertex, bool IsNew, int Definition)? FindOrAddIntersectionVertex(Point3d position, double pointTolerance,
        ProtoBoundaryContact first, ProtoBoundaryContact second, (ICurve3d Curve, double Parameter)? crossing = null,
        CancellationToken cancellationToken = default)
    {
        ValidatePosition(position, nameof(position));
        ValidateTolerance(pointTolerance, nameof(pointTolerance));
        cancellationToken.ThrowIfCancellationRequested();

        if (IsCoincidentLineCrossing(first, second))
            return null;

        var firstVertex = first.Vertex;
        var secondVertex = second.Vertex;
        if (firstVertex is { } a && secondVertex is { } b && a.Point.OffsetFrom(b.Point).Length > a.Tolerance + b.Tolerance)
            return null;

        var region = ReadCrossingRegion(position, pointTolerance, first, second, crossing, cancellationToken);
        var within = FindVertex(position, pointTolerance, region, cancellationToken);
        var found = FindVertexHoldingCrossing(position, first, second, within, cancellationToken);
        var id = found ?? AddVertex(position, pointTolerance);
        NoteRegion(id, region);
        if (firstVertex is { } atFirst)
            NoteRegion(id, ContactRegion3d.FromPoint(atFirst.Point, pointTolerance));
        if (secondVertex is { } atSecond)
            NoteRegion(id, ContactRegion3d.FromPoint(atSecond.Point, pointTolerance));

        var definitions = GetDefinitions(id);
        for (var index = 0; index < definitions.Length; index++)
        {
            var definition = definitions[index];
            if (!MatchesCrossingSources(definition, first, second))
                continue;
            // The crossing region groups contacts for resolution. An imprinted section still needs its own
            // boundary stations when that region reaches farther than its geometric tolerance.
            if (crossing is null || definition.Position.OffsetFrom(position).Length <= Math.Max(pointTolerance, definition.Tolerance))
            {
                RefineDefinition(index);
                return (id, false, index);
            }
        }
        var indexOfNewDefinition = definitions.Length;
        AddDefinition(id, new(position, pointTolerance, first, second));
        RefineDefinition(indexOfNewDefinition);
        return (id, !found.HasValue, indexOfNewDefinition);

        void RefineDefinition(int index)
        {
            if (crossing is not { } guide)
                return;
            var (edge, face) = first.IsOnFace ? (second, first) : (first, second);
            if (!face.IsOnFace || edge.RunsAlongSeam || edge.ReadEdge() is not { } rail)
                return;
            try
            {
                var jet = guide.Curve.EvaluateJet(guide.Parameter, SplineKnotSide.Right);
                var noWork = edge.Body.GetEdge(edge.Witness.Edge!.Value).Tolerance / 2000;
                if (jet.Position.OffsetFrom(edge.Witness.Point).Length <= noWork &&
                    jet.Position.OffsetFrom(face.Witness.Point).Length <= noWork &&
                    edge.Witness.Point.OffsetFrom(face.Witness.Point).Length <= noWork)
                    return;
                var edgeTangent = rail.Curve.EvaluateJet(rail.Parameter,
                    edge.Witness.EdgeSide ?? SplineKnotSide.Right).FirstDerivative;
                if (jet.FirstDerivative.TryNormalizeDirection(out var a) && edgeTangent.TryNormalizeDirection(out var b) &&
                    a.Cross(b).Length > 1e-12)
                    PlaceOnThreeSurfaces(id, index, allowParametric: true, cancellationToken);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                // The previously resolved vertex still owns the classified contact.
            }
        }
    }

    private ContactRegion3d ReadCrossingRegion(Point3d position, double tolerance, ProtoBoundaryContact first,
        ProtoBoundaryContact second, (ICurve3d Curve, double Parameter)? crossing, CancellationToken cancellationToken)
    {
        var a = first.ReadEdge();
        var b = second.ReadEdge();
        (ICurve3d Curve, double Parameter, Vector3d Direction, double Reach)? worst = null;
        if (crossing is { } guide)
        {
            if (!first.RunsAlongSeam && a is { } firstEdge)
                Consider(firstEdge, guide);
            if (!second.RunsAlongSeam && b is { } secondEdge)
                Consider(secondEdge, guide);
        }
        else if (a is { } firstEdge && b is { } secondEdge)
            Consider(secondEdge, firstEdge);
        else if (a is { } edgeA && second.IsOnFace)
            Consider(edgeA, null);
        else if (b is { } edgeB && first.IsOnFace)
            Consider(edgeB, null);

        if (worst is not { } selected)
            return ContactRegion3d.FromPoint(position, tolerance);
        var line = new Line3d(position, selected.Direction);
        var departure = CurveProximity.GetTangentDeparture(selected.Curve, selected.Parameter, line, selected.Reach, cancellationToken);
        return ContactRegion3d.FromCrossing(position, tolerance, selected.Direction, _captureDistance,
            departure is { } enclosed ? (selected.Reach, enclosed) : null);

        void Consider((ICurve3d Curve, double Parameter) edge, (ICurve3d Curve, double Parameter)? intersecting)
        {
            Vector3d tangent;
            try
            {
                tangent = edge.Curve.EvaluateJet(edge.Parameter, SplineKnotSide.Right).FirstDerivative;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return;
            }
            if (!tangent.TryNormalizeDirection(out var direction))
                return;

            var bound = intersecting is { } other
                ? CurveProximity.GetCrossingReach(other.Curve, other.Parameter, edge.Curve, edge.Parameter,
                    position, tolerance, cancellationToken)
                : null;
            var reach = Math.Min(bound ?? _captureDistance, _captureDistance);
            if (worst is null || reach > worst.Value.Reach)
                worst = (edge.Curve, edge.Parameter, direction, reach);
        }
    }
}
