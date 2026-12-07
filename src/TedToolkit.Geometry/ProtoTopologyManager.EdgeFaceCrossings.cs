// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts find_proto_vertex_holding and edge_piece_in_face_band in topology/proto_topology/p3.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private ProtoVertexId? FindVertexHoldingCrossing(Point3d position, ProtoBoundaryContact first,
        ProtoBoundaryContact second, ProtoVertexId? within, CancellationToken cancellationToken)
    {
        var edgeIsFirst = second.IsOnFace && first.ReadEdge().HasValue;
        if (!edgeIsFirst && !(first.IsOnFace && second.ReadEdge().HasValue))
            return within;
        var edgeContact = edgeIsFirst ? first : second;
        var faceContact = edgeIsFirst ? second : first;
        if (edgeContact.Witness.EdgeParameter is not { } at || faceContact.Witness.SurfaceParameters is not { } seed ||
            !double.IsFinite(seed.X) || !double.IsFinite(seed.Y))
            return within;
        var edge = edgeContact.Body.GetEdge(edgeContact.Witness.Edge!.Value);
        var face = faceContact.Body.GetFace(faceContact.Witness.Face!.Value);
        var sourceZone = edgeContact.SourceTolerance ?? _contactTolerance;
        ValidateTolerance(sourceZone, nameof(ProtoBoundaryContact.SourceTolerance));
        var nearest = within is { } id ? RequireVertex(id).Position.OffsetFrom(position).Length : double.PositiveInfinity;
        var result = within;
        foreach (var candidate in _activeVertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = RequireVertex(candidate);
            var distance = vertex.Position.OffsetFrom(position).Length;
            if (candidate == within || !(distance < nearest))
                continue;
            foreach (var definition in vertex.Definitions)
            {
                if (!MatchesCrossingSources(definition, first, second))
                    continue;
                var oldEdge = (edgeIsFirst ? definition.First : definition.Second)!.Value.Witness;
                var oldFace = (edgeIsFirst ? definition.Second : definition.First)!.Value.Witness;
                if (oldEdge.EdgeParameter is not { } there)
                    continue;
                var oldGap = Math.Max(oldEdge.Point.OffsetFrom(oldFace.Point).Length, Math.Max(oldEdge.Distance, oldFace.Distance));
                var gap = Math.Max(oldGap, edgeContact.Witness.Distance);
                const double maximumLocalToleranceRatio = 1000;
                var band = sourceZone + Math.Max(edge.Tolerance, Math.Min(gap, maximumLocalToleranceRatio * sourceZone));
                if (!IsEdgeInFaceBand(edge, new(there, at), faceContact.Body, face, seed, band, cancellationToken))
                    continue;
                result = candidate;
                nearest = distance;
                break;
            }
        }
        return result;
    }

    private static bool MatchesCrossingSources(ProtoVertexDefinition definition, ProtoBoundaryContact first,
        ProtoBoundaryContact second) =>
        definition.First is { } a && definition.Second is { } b && first.HasSameEntity(a) && second.HasSameEntity(b);

    private static bool IsEdgeInFaceBand(BrepEdge edge, ParameterInterval range, Brep body, BrepFace face, Point2d seed,
        double band, CancellationToken cancellationToken)
    {
        var curve = edge.Curve;
        while (curve is BoundedUvCurve bounded)
            curve = bounded.Source;
        if (!(double.IsFinite(band) && band >= 0 && edge.Interval.Min <= range.Min && range.Max <= edge.Interval.Max) ||
            curve is CompositeCurve3d || !CurveProximity.IsConnected(curve, range))
            return false;
        try
        {
            var domain = new FaceUvRegion(body, face).Domain;
            if (ReadFoot(range.Min, SplineKnotSide.Right, seed) is not { } first ||
                ReadFoot(range.Max, SplineKnotSide.Left, seed) is not { } last ||
                !Crosses(range.Min, SplineKnotSide.Right, first.Normal) || !Crosses(range.Max, SplineKnotSide.Left, last.Normal))
                return false;

            const int maximumHalvings = 10;
            var pending = new Stack<FaceBandPiece>();
            pending.Push(new(range.Min, first, range.Max, last, 0));
            while (pending.TryPop(out var piece))
            {
                cancellationToken.ThrowIfCancellationRequested();
                ParameterInterval interval = new(piece.Start, piece.End);
                // The two endpoint distances plus the arc length cover the two ends of the same path.
                if (curve.TryGetLengthBounds(interval, band, out var length, cancellationToken) &&
                    (((RoundedInterval)piece.First.Distance + piece.Last.Distance + length.Upper) * .5).High <= band)
                    continue;
                var middle = interval.Evaluate(.5);
                if (piece.Depth == maximumHalvings || !(piece.Start < middle && middle < piece.End) ||
                    ReadFoot(middle, SplineKnotSide.Right, piece.First.Parameters) is not { } mid)
                    return false;
                pending.Push(new(piece.Start, piece.First, middle, mid, piece.Depth + 1));
                pending.Push(new(middle, mid, piece.End, piece.Last, piece.Depth + 1));
            }
            return true;

            FaceBandFoot? ReadFoot(double parameter, SplineKnotSide side, Point2d guess)
            {
                var point = curve.Evaluate(parameter, side);
                if (!point.IsFinite || !Brep.TryProjectFaceSupport(face, point, false, guess, out var drop, out var normal, domain) ||
                    !CertifiedCurveSegments.TryGetPoint(curve, parameter, side, out var source) ||
                    !face.NurbsForm.TryGetPointBounds(drop.Parameters, out var bounds))
                    return null;
                var target = new RoundedVector3d(new(bounds.Min.X, bounds.Max.X),
                    new(bounds.Min.Y, bounds.Max.Y), new(bounds.Min.Z, bounds.Max.Z));
                var distance = (source - target).Length().High;
                return distance <= band ? new(drop.Parameters, distance, normal) : null;
            }

            bool Crosses(double parameter, SplineKnotSide side, Vector3d normal)
            {
                const double coincidenceTangentSine = .017;
                var derivative = curve.EvaluateJet(parameter, side).FirstDerivative;
                return derivative.TryNormalizeDirection(out var direction) && Math.Abs(direction.Dot(normal)) >= coincidenceTangentSine;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private readonly record struct FaceBandFoot(Point2d Parameters, double Distance, Vector3d Normal);

    private readonly record struct FaceBandPiece(double Start, FaceBandFoot First, double End, FaceBandFoot Last, int Depth);
}
