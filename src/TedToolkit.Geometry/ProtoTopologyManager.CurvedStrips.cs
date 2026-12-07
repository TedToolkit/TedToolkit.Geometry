// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the prepublication decision in boolean/topology_intersector/curved_strip.rs.

using FaceReference = (TedToolkit.Geometry.Brep Body, TedToolkit.Geometry.BrepFaceId Face);
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private static void DropCurvedStripCrossings(List<PreparedFacePair> pairs, double tolerance,
        CancellationToken cancellationToken)
    {
        var coincident = new HashSet<(FaceReference, FaceReference)>();
        foreach (var pair in pairs)
            if (pair.Sections.Any(entry => entry.Coincident && entry.Section.Pieces.Count > 0))
            {
                coincident.Add((pair.First, pair.Second));
                coincident.Add((pair.Second, pair.First));
            }
        if (coincident.Count == 0)
            return;

        var dropped = new List<(PreparedFaceIntersection Section, HashSet<PreparedFaceEdge> Pieces)>();
        foreach (var pair in pairs)
        foreach (var (section, isCoincident) in pair.Sections)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (isCoincident)
                continue;
            var rejected = new HashSet<PreparedFaceEdge>();
            foreach (var piece in section.Pieces)
            {
                if (CanDropOn(pair.Second, pair.First, section.SecondTrim, first: false, section, piece) ||
                    CanDropOn(pair.First, pair.Second, section.FirstTrim, first: true, section, piece))
                    rejected.Add(piece);
            }
            if (rejected.Count > 0)
                dropped.Add((section, rejected));
        }

        // All event checks above read the original prepared intersections.
        foreach (var (section, pieces) in dropped)
        {
            var unused = new HashSet<FaceIntersectionStation>();
            foreach (var piece in pieces)
            {
                unused.Add(piece.Start);
                unused.Add(piece.End);
            }
            section.Pieces.RemoveAll(pieces.Contains);
            foreach (var piece in section.Pieces)
            {
                unused.Remove(piece.Start);
                unused.Remove(piece.End);
            }
            foreach (var station in unused)
                section.Contacts.Remove(station);
        }

        bool CanDropOn(FaceReference a, FaceReference b, ICurve2d trim, bool first,
            PreparedFaceIntersection section, PreparedFaceEdge piece)
        {
            var middle = ReadSide(piece.Sources, first);
            if (!middle.IsOnFace || trim is not ICurve3d uv)
                return false;
            var start = ReadSide(section.Contacts[piece.Start].Sources, first).Witness;
            var end = ReadSide(section.Contacts[piece.End].Sources, first).Witness;
            if (start.Vertex is null && end.Vertex is null)
                return false;
            var face = a.Body.GetFace(a.Face);
            if (face.Plane is not null ||
                face.SurfaceLabel is not null && face.ProceduralBlend is null && face.ProceduralSweep is null)
                return false;
            var deviation = face.ProceduralBlend?.FormDeviationBound ?? face.ProceduralSweep?.FormDeviationBound ?? 0;
            if (!(deviation >= 0 && deviation < tolerance))
                return false;

            try
            {
                var support = ReadCertifiedAnalyticSupport(b.Body.GetFace(b.Face), tolerance, cancellationToken);
                if (support.Surface is null)
                    return false;
                return start.Vertex is { } x && Certify(x, end, piece.Interval.Min, piece.Interval.Max) ||
                    end.Vertex is { } y && Certify(y, start, piece.Interval.Max, piece.Interval.Min);

                bool Certify(BrepVertexId x, BrepClosestPoint far, double tx, double tf)
                {
                    if (far.Vertex is null && (far.Edge is null || far.EdgeParameter is null))
                        return false;
                    var crossing = new CurvedStripBoundary(uv, tx, tf);
                    if (!LiftMeets(face.Surface, crossing.Start, section.Curve.Evaluate(tx), deviation, tolerance) ||
                        !LiftMeets(face.Surface, crossing.End, section.Curve.Evaluate(tf), deviation, tolerance))
                        return false;
                    foreach (var edgeId in a.Body.GetFaceEdgeIds(a.Face))
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        var edge = a.Body.GetEdge(edgeId);
                        if (CurvedStripGeometry.EndAt(edge, x) is not { } atStart ||
                            (atStart ? edge.EndVertex : edge.StartVertex) is not { } v ||
                            far.Vertex is { } target && target != v || far.Edge == edgeId ||
                            !IsCoincidentNeighbor(a, b, edgeId, coincident) ||
                            ReadCurvedStripTrim(a, edgeId, edge) is not { } edgeTrim)
                            continue;
                        var alongEdge = new CurvedStripBoundary(edgeTrim, atStart ? edge.Interval.Max : edge.Interval.Min,
                            atStart ? edge.Interval.Min : edge.Interval.Max);
                        if (!MeetsVertex(a.Body, v, face.Surface, alongEdge.Start, deviation) ||
                            !MeetsVertex(a.Body, x, face.Surface, alongEdge.End, deviation))
                            continue;

                        CurvedStripBoundary? side = null;
                        BrepEdge sideEdge = default;
                        if (far.Vertex is null && far.Edge is { } n && far.EdgeParameter is { } tc)
                        {
                            sideEdge = a.Body.GetEdge(n);
                            if (CurvedStripGeometry.EndAt(sideEdge, v) is not { } vAtStart ||
                                !sideEdge.Interval.Contains(tc) || ReadCurvedStripTrim(a, n, sideEdge) is not { } sideTrim)
                                continue;
                            var tv = vAtStart ? sideEdge.Interval.Min : sideEdge.Interval.Max;
                            var tw = vAtStart ? sideEdge.Interval.Max : sideEdge.Interval.Min;
                            var w = vAtStart ? sideEdge.EndVertex : sideEdge.StartVertex;
                            var alongSide = new CurvedStripBoundary(sideTrim, tc, tv);
                            if (tc == tv || !MeetsVertex(a.Body, v, face.Surface, alongSide.End, deviation) ||
                                !LiftMeets(face.Surface, alongSide.Start, sideEdge.Curve.Evaluate(tc), deviation,
                                    tolerance + sideEdge.Tolerance) ||
                                OtherEventOn(a.Body, n, v, w, tw, alongSide.Interval, section, piece))
                                continue;
                            side = alongSide;
                        }

                        CurvedStripBoundary[] boundary = side is { } third ? [crossing, third, alongEdge] : [crossing, alongEdge];
                        var usableTolerance = ((Interval)tolerance).TightSubtract(support.Allowance).Low;
                        var floor = .01 * tolerance;
                        if (CurvedStripGeometry.IsWithinSupport(face.Surface, support.Surface, deviation, usableTolerance,
                                boundary, cancellationToken) &&
                            CurvedStripGeometry.IsLiftWithin(section.Curve, crossing, face.Surface, deviation, tolerance,
                                floor, cancellationToken) &&
                            (side is null || CurvedStripGeometry.IsLiftWithin(sideEdge.Curve, side.Value, face.Surface, deviation,
                                ((Interval)tolerance).TightAdd(sideEdge.Tolerance).Low, floor, cancellationToken)))
                            return true;
                    }
                    return false;
                }
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                // A chart or spline that cannot be certified keeps its prepared crossing.
                return false;
            }
        }

        bool MeetsVertex(Brep body, BrepVertexId vertex, BSplineSurface net, Point2d uv, double deviation)
        {
            var entity = body.GetVertex(vertex);
            return LiftMeets(net, uv, entity.Point, deviation, tolerance + entity.Tolerance);
        }

        bool OtherEventOn(Brep body, BrepEdgeId edge, BrepVertexId near, BrepVertexId? far, double farParameter,
            ParameterInterval range, PreparedFaceIntersection ownSection, PreparedFaceEdge ownPiece)
        {
            foreach (var pair in pairs)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var point in pair.Points)
                    if (OnPiece(point.First) || OnPiece(point.Second))
                        return true;
                foreach (var (section, _) in pair.Sections)
                {
                    foreach (var (station, contact) in section.Contacts)
                        if ((!ReferenceEquals(ownSection, section) || station != ownPiece.Start && station != ownPiece.End) &&
                            (OnPiece(contact.Sources.First) || OnPiece(contact.Sources.Second)))
                            return true;
                    if (!ReferenceEquals(ownSection, section))
                        continue;
                    foreach (var piece in section.Pieces)
                        if (piece != ownPiece && (AtStation(piece.Start) || AtStation(piece.End)))
                            return true;
                }
            }
            return false;

            bool AtStation(FaceIntersectionStation station)
            {
                var sources = ownSection.Contacts[station].Sources;
                return OnPiece(sources.First) || OnPiece(sources.Second);
            }

            bool OnPiece(ProtoBoundaryContact contact) => ReferenceEquals(contact.Body, body) &&
                CurvedStripGeometry.IsEventOnEdgePiece(contact.Witness, edge, near, far, farParameter, range);
        }
    }

    private static ProtoBoundaryContact ReadSide(ProtoEdgeSources sources, bool first) =>
        first ? sources.First : sources.Second;

    private static bool IsCoincidentNeighbor(FaceReference owner, FaceReference support, BrepEdgeId edge,
        HashSet<(FaceReference, FaceReference)> coincident)
    {
        var ownUses = 0;
        BrepFaceId? neighbor = null;
        foreach (var use in owner.Body.GetRadialEdgeUses(edge))
        {
            if (use.Face == owner.Face)
                ownUses++;
            else
                neighbor ??= use.Face;
        }
        return ownUses == 1 && neighbor is { } other && coincident.Contains(((owner.Body, other), support));
    }

    private static ICurve3d? ReadCurvedStripTrim(FaceReference owner, BrepEdgeId edgeId, BrepEdge edge)
    {
        if (!(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)))
            return null;
        var loops = owner.Body.GetFace(owner.Face).Loops;
        BrepEdgeUseReference? occurrence = null;
        foreach (var use in owner.Body.GetRadialEdgeUses(edgeId))
        {
            if (use.Face != owner.Face)
                continue;
            if (occurrence.HasValue)
                return null;
            occurrence = use;
        }
        if (occurrence is not { } match)
            return null;
        var curve = owner.Body.GetLoop(loops[match.LoopIndex]).GetTrim(match.TrimIndex).ParameterCurve;
        if (curve is BSplineCurve or HomogeneousBSplineCurve or BSplineCurve2d or HomogeneousBSplineCurve2d &&
            curve.DomainStart == edge.Interval.Min && curve.DomainEnd == edge.Interval.Max)
            return curve;
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        return BrepCurveGeometry.ReadExactAffineSpline(curve, domain)?.Reparameterize(edge.Interval);
    }

    private static bool LiftMeets(BSplineSurface net, Point2d uv, Point3d point, double deviation, double tolerance)
    {
        var domain = net.ActiveSurfaceBounds;
        return domain.U.Contains(uv.X) && domain.V.Contains(uv.Y) &&
            (net.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length + deviation) <= tolerance;
    }

    private static (ISurface3d? Surface, double Allowance) ReadCertifiedAnalyticSupport(BrepFace face, double tolerance,
        CancellationToken cancellationToken)
    {
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return default;
        if (face.Plane is { } plane)
            return (plane, 0);
        ISurface3d? support = face.SurfaceLabel switch
        {
            CylinderFaceLabel { Radius: > 0 } cylinder => new CylinderSurface3d(cylinder.Frame, cylinder.Radius),
            ConeFaceLabel { RadiusAtOrigin: > 0, HalfAngleRadians: 0 } cylinder =>
                new CylinderSurface3d(cylinder.Frame, cylinder.RadiusAtOrigin),
            ConeFaceLabel cone => new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            _ => null,
        };
        // Analytic labels accompany spline faces. Check their agreement before treating the label as the support.
        var allowance = tolerance / 16;
        return support is not null &&
            face.Surface.IsWithinStripSupport(face.Surface.ActiveSurfaceBounds, support, 0, allowance, cancellationToken)
            ? (support, allowance) : default;
    }
}
