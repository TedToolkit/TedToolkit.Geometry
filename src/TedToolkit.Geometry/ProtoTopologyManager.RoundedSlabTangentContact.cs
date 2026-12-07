// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Source witness: solidcore/tests/boolean_api.rs::a_slab_a_hair_past_a_fillets_tangent_line_joins_valid.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private Dictionary<ProtoEdgeId, double>? _roundedSlabMateReach;
    internal bool HasRoundedSlabContact { get; private set; }

    private sealed record RoundedSlabTangentContact(PreparedFacePair NearPair, PreparedFaceIntersection NearSection,
        bool RoundedFirst, BrepEdgeId Rail, BrepVertexId BottomRailVertex, double TopRailParameter,
        BrepEdgeId BottomConnectorSource, BrepEdgeId SlabBottomEdge, BrepEdgeId SlabTopEdge, Point3d Bottom, Point3d Top,
        Point3d RailBottom, Point3d RailTop, double Reach, double Roundoff);

    internal static bool CanTryRoundedSlabContact(Brep first, Brep second) =>
        CountCylinders(first) + CountCylinders(second) == 1;

    private static int CountCylinders(Brep body)
    {
        var count = 0;
        foreach (var face in body.Faces)
            if (face.SurfaceLabel is CylinderFaceLabel)
                count++;
        return count;
    }

    private static bool TryPairRoundedSlabContact(List<PreparedFacePair> prepared, double tolerance,
        CancellationToken cancellationToken)
    {
        if (ReadRoundedSlabTangentContact(prepared, tolerance, cancellationToken) is not { } plan)
            return false;
        var near = plan.RoundedFirst ? plan.NearPair.First : plan.NearPair.Second;
        var rail = near.Body.GetEdge(plan.Rail);
        var railStart = rail.StartVertex == plan.BottomRailVertex ? rail.Interval.Min : rail.Interval.Max;
        var railMiddleParameter = new ParameterInterval(railStart, plan.TopRailParameter).Midpoint;
        var railMiddle = rail.Curve.Evaluate(railMiddleParameter);
        var gap = Math.Max(RoundedGap(plan.Bottom, plan.RailBottom), RoundedGap(plan.Top, plan.RailTop));
        var reach = Math.Max(tolerance, ((RoundedInterval)gap).TightAdd(4 * plan.Roundoff).High);
        if (!(reach <= plan.Reach))
            return false;
        var edits = new List<(PreparedFacePair Pair, int Section, PreparedFaceIntersection Replacement)>();
        foreach (var pair in prepared)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var point in pair.Points)
                if (NearStation(point.First.Witness.Point) || NearStation(point.Second.Witness.Point))
                    return false;
            for (var index = 0; index < pair.Sections.Count; index++)
            {
                var section = pair.Sections[index].Section;
                var contacts = new Dictionary<FaceIntersectionStation, PreparedFaceContact>(section.Contacts);
                var moved = new Dictionary<FaceIntersectionStation, Point2d>();
                foreach (var (station, contact) in section.Contacts)
                {
                    var bottom = contact.Guide.OffsetFrom(plan.Bottom).Length <= plan.Roundoff;
                    var top = contact.Guide.OffsetFrom(plan.Top).Length <= plan.Roundoff;
                    if (!bottom && !top)
                    {
                        if (NearStation(contact.Guide))
                            return false;
                        continue;
                    }
                    var rounded = plan.RoundedFirst ? contact.Sources.First : contact.Sources.Second;
                    var slab = plan.RoundedFirst ? contact.Sources.Second : contact.Sources.First;
                    if (rounded.Witness.Face is not { } face ||
                        slab.Witness.Edge != (bottom ? plan.SlabBottomEdge : plan.SlabTopEdge) ||
                        !ReferenceEquals(near.Body, rounded.Body) ||
                        (bottom ? rounded.Witness.Vertex != plan.BottomRailVertex && rounded.Witness.Edge != plan.BottomConnectorSource
                            : !rounded.IsOnFace || face != near.Face))
                        return false;
                    var model = bottom ? plan.RailBottom : plan.RailTop;
                    if (RoundedGap(model, slab.Witness.Point) > reach ||
                        !TryReadRoundedSlabUv(rounded.Body, face, model, plan.Roundoff, out var uv))
                        return false;
                    var witness = bottom
                        ? new BrepClosestPoint(model, RoundedGap(model, contact.Guide), vertex: plan.BottomRailVertex, face: face, surfaceParameters: uv)
                        : new BrepClosestPoint(model, RoundedGap(model, contact.Guide), edge: plan.Rail, edgeParameter: plan.TopRailParameter,
                            edgeSide: SplineKnotSide.Right, face: face, surfaceParameters: uv);
                    rounded = rounded with { Witness = witness, RunsAlongSeam = top, KeepImprintStation = true, SourceTolerance = reach };
                    contacts[station] = contact with { Sources = WithRounded(contact.Sources, rounded), RoundedSlabTolerance = reach };
                    moved.Add(station, uv);
                }
                if (moved.Count == 0)
                    continue;
                if (section.Conic is not null || section.Pieces is not [var piece])
                    return false;
                var source = plan.RoundedFirst ? piece.Sources.First : piece.Sources.Second;
                if (source.Witness.Face is not { } sourceFace)
                    return false;
                var updated = section with { Contacts = contacts };
                if (ReferenceEquals(section, plan.NearSection))
                {
                    if (moved.Count != 2 || !TryReadRoundedSlabUv(near.Body, near.Face, railMiddle, plan.Roundoff, out var uv))
                        return false;
                    source = source with
                    {
                        Witness = new(railMiddle, RoundedGap(railMiddle, section.Curve.Evaluate(piece.Interval.Midpoint)), edge: plan.Rail,
                            edgeParameter: railMiddleParameter, edgeSide: SplineKnotSide.Right, face: near.Face, surfaceParameters: uv),
                        RunsAlongSeam = true,
                        SourceTolerance = reach,
                    };
                }
                else if (source.IsOnFace)
                {
                    var original = plan.RoundedFirst ? section.FirstTrim : section.SecondTrim;
                    if (!TryReadRoundedSlabSegment(new(section.Curve, piece.Interval, null, null), out var a, out var b) ||
                        original is not ICurve3d spatialUv ||
                        BrepCurveGeometry.ReadExactAffineSpline(spatialUv, piece.Interval) is not { Degree: 1, ControlPoints.Length: 2 } ||
                        !ReadRoundedSlabPlane(near.Body.GetFace(sourceFace), out var support))
                        return false;
                    var u = moved.TryGetValue(piece.Start, out var first) ? first : original.Evaluate(piece.Interval.Min);
                    var v = moved.TryGetValue(piece.End, out var last) ? last : original.Evaluate(piece.Interval.Max, SplineKnotSide.Left);
                    var domain = near.Body.GetFace(sourceFace).Surface.ActiveSurfaceBounds;
                    if (!domain.Contains(u) || !domain.Contains(v) ||
                        !RoundedSlabLiftFits(support, u, a, reach) || !RoundedSlabLiftFits(support, v, b, reach))
                        return false;
                    var range = piece.Interval;
                    var parameters = new BSplineCurve2d(1, [u, v], [range.Min, range.Min, range.Max, range.Max]);
                    updated = plan.RoundedFirst ? updated with { FirstTrim = parameters } : updated with { SecondTrim = parameters };
                }
                var changed = piece with { Sources = WithRounded(piece.Sources, source), RoundedSlabTolerance = reach };
                edits.Add((pair, index, updated with { Pieces = [changed] }));
            }
        }
        if (!edits.Any(edit => ReferenceEquals(edit.Pair, plan.NearPair) && ReferenceEquals(edit.Pair.Sections[edit.Section].Section, plan.NearSection)))
            return false;
        // Every contributing pair was checked before replacing any published input.
        foreach (var (pair, i, updated) in edits)
            pair.Sections[i] = (updated, pair.Sections[i].Coincident);
        return true;

        bool NearStation(Point3d point) => point.OffsetFrom(plan.Bottom).Length <= reach || point.OffsetFrom(plan.Top).Length <= reach;

        ProtoEdgeSources WithRounded(ProtoEdgeSources sources, ProtoBoundaryContact rounded) => plan.RoundedFirst
            ? sources with { First = rounded }
            : sources with { Second = rounded };
    }

    private static bool TryReadRoundedSlabUv(Brep body, BrepFaceId face, Point3d point, double roundoff, out Point2d uv)
    {
        uv = default;
        var entity = body.GetFace(face);
        if (!ReadRoundedSlabPlane(entity, out var support) ||
            SurfaceProjector.ProjectPlaneDisplacement(support.Chart, point.OffsetFrom(support.Chart.Origin)) is not { } projected)
            return false;
        uv = entity.Surface.ActiveSurfaceBounds.Clamp(projected);
        return RoundedSlabLiftFits(support, uv, point, roundoff);
    }

    private static bool RoundedSlabLiftFits(RoundedSlabPlane support, Point2d uv, Point3d point, double limit) =>
        ((RoundedInterval)support.ChartGap).TightAdd(SurfaceIntersections.BoundPlaneLift(support.Chart, uv, point)).High <= limit;

    private static double RoundedGap(Point3d a, Point3d b) =>
        (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().High;

    private void NoteRoundedSlabMate(ProtoEdgeId id, ProtoEdge candidate, double reach)
    {
        var found = GetEdge(id);
        if (ReferenceEquals(found.Curve, candidate.Curve) && found.Start == candidate.Start && found.End == candidate.End &&
            found.Interval == candidate.Interval && found.Definition?.Sources is { } actual && candidate.Definition?.Sources is { } source &&
            actual.First.HasSameEntity(source.First) && actual.Second.HasSameEntity(source.Second))
            (_roundedSlabMateReach ??= []).TryAdd(id, reach);
    }

    internal Dictionary<(BrepEdgeId First, BrepEdgeId Second), double>? ReadRoundedSlabMates(ProtoFaceSectionImprint first,
        ProtoFaceSectionImprint second)
    {
        if (_roundedSlabMateReach is not { } sections)
            return null;
        var result = new Dictionary<(BrepEdgeId, BrepEdgeId), double>();
        foreach (var (section, reach) in sections)
            if (first.Edges.TryGetValue((section, false), out var a) && second.Edges.TryGetValue((section, true), out var b))
                result.TryAdd((a, b), reach);
        return result;
    }

    // Read the geometry and existing station identities before proposing any changes to the prepared intersections.
    private static RoundedSlabTangentContact? ReadRoundedSlabTangentContact(IReadOnlyList<PreparedFacePair> prepared,
        double tolerance, CancellationToken cancellationToken)
    {
        PreparedFacePair? floor = null;
        foreach (var pair in prepared)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!pair.Sections.Any(item => item.Coincident && item.Section.Pieces.Count > 0))
                continue;
            if (floor is not null)
                return null;
            floor = pair;
        }
        if (floor is not { } floorPair || !ReadRoundedSlabPlane(floorPair.First.Body.GetFace(floorPair.First.Face), out var floorPlane) ||
            !ReadRoundedSlabPlane(floorPair.Second.Body.GetFace(floorPair.Second.Face), out var peerFloorPlane))
            return null;

        RoundedSlabTangentContact? found = null;
        foreach (var pair in prepared)
        {
            if (pair.First == floorPair.First || pair.Second == floorPair.Second || pair.Points.Count != 0)
                continue;
            if (!ReadRoundedSlabPlane(pair.First.Body.GetFace(pair.First.Face), out var firstPlane) ||
                !ReadRoundedSlabPlane(pair.Second.Body.GetFace(pair.Second.Face), out var secondPlane))
                continue;
            foreach (var (section, coincident) in pair.Sections)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (coincident || section.Curve is not (LineSegment3d or Line3d) || section.Pieces is not [var piece] ||
                    !piece.Sources.First.IsOnFace || !piece.Sources.Second.IsOnFace)
                    continue;
                var (first, second) = (section.Contacts[piece.Start], section.Contacts[piece.End]);
                var scale = Math.Max(first.Guide.MaximumMagnitude, second.Guide.MaximumMagnitude);
                var roundoff = CertifiedGeometry.Gamma(256) * scale;
                if (!(roundoff > 0 && roundoff <= tolerance / 64) || floorPlane.ChartGap > roundoff ||
                    peerFloorPlane.ChartGap > roundoff || firstPlane.ChartGap > roundoff || secondPlane.ChartGap > roundoff)
                    continue;
                var (bottom, top) = (first, second);
                if (Math.Abs(floorPlane.Normal.Dot(second.Guide.OffsetFrom(floorPlane.Chart.Origin))) <
                    Math.Abs(floorPlane.Normal.Dot(first.Guide.OffsetFrom(floorPlane.Chart.Origin))))
                    (bottom, top) = (second, first);
                if (Math.Abs(floorPlane.Normal.Dot(bottom.Guide.OffsetFrom(floorPlane.Chart.Origin))) > roundoff ||
                    !top.Guide.OffsetFrom(bottom.Guide).TryGetLengthAndDirection(out var height, out var axis) ||
                    !(height > tolerance) || axis.Cross(floorPlane.Normal).Length > CertifiedGeometry.Gamma(256))
                    continue;
                var forward = ReadSide(roundedFirst: true);
                var reverse = ReadSide(roundedFirst: false);
                if (forward is not null && reverse is not null || found is not null && (forward is not null || reverse is not null))
                    return null;
                found ??= forward ?? reverse;

                RoundedSlabTangentContact? ReadSide(bool roundedFirst)
                {
                    var flat = roundedFirst ? pair.First : pair.Second;
                    var near = roundedFirst ? pair.Second : pair.First;
                    var roundedFloor = roundedFirst ? floorPair.First : floorPair.Second;
                    var slabFloor = roundedFirst ? floorPair.Second : floorPair.First;
                    var flatPlane = roundedFirst ? firstPlane : secondPlane;
                    var nearPlane = roundedFirst ? secondPlane : firstPlane;
                    var lower = roundedFirst ? bottom.Sources.Second : bottom.Sources.First;
                    var upper = roundedFirst ? top.Sources.Second : top.Sources.First;
                    if (lower.Witness.Edge is not { } lowerEdge || upper.Witness.Edge is not { } upperEdge || lowerEdge == upperEdge ||
                        !IsEdgeBetween(near.Body, lowerEdge, near.Face, slabFloor.Face, out _) ||
                        !IsEdgeBetween(near.Body, upperEdge, near.Face, null, out var slabCeiling) || slabCeiling == slabFloor.Face ||
                        !ReadRoundedSlabPlane(near.Body.GetFace(slabCeiling), out var ceiling) ||
                        ceiling.ChartGap > roundoff || ceiling.Normal.Cross(floorPlane.Normal).Length > CertifiedGeometry.Gamma(256) ||
                        Math.Abs(flatPlane.Normal.Dot(nearPlane.Normal)) > CertifiedGeometry.Gamma(256))
                        return null;

                    var middle = section.Curve.Evaluate(piece.Interval.Midpoint);
                    if (SurfaceProjector.ProjectPlaneDisplacement(flatPlane.Chart, middle.OffsetFrom(flatPlane.Chart.Origin)) is not { } midUv ||
                        flat.Body.ClassifyFaceUv(flat.Face, midUv, tolerance: 0).Location != BrepFacePointLocation.Interior)
                        return null;

                    RoundedSlabTangentContact? result = null;
                    foreach (var railId in flat.Body.GetFaceEdgeIds(flat.Face))
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        if (!IsEdgeBetween(flat.Body, railId, flat.Face, null, out var wallId) ||
                            flat.Body.GetFace(wallId) is not { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralBlend: null,
                                ProceduralSweep: null, OffsetDefinition: null, DraftedSurface: null } wall)
                            continue;
                        var rail = flat.Body.GetEdge(railId);
                        if (!TryReadRoundedSlabSegment(rail, out var p, out var q) || rail.StartVertex is not { } pVertex ||
                            rail.EndVertex is not { } qVertex)
                            continue;
                        var railInterval = rail.Interval;
                        var pParameter = railInterval.Min;
                        var qParameter = railInterval.Max;
                        if (q.OffsetFrom(p).Dot(axis) < 0)
                            (p, q, pVertex, pParameter, qParameter) = (q, p, qVertex, qParameter, pParameter);
                        var delta = bottom.Guide.OffsetFrom(p);
                        var roof = p.Along(axis, height);
                        var roofDelta = top.Guide.OffsetFrom(roof);
                        var gap = (new RoundedVector3d(bottom.Guide) - new RoundedVector3d(p)).ScaledLength().High;
                        // The native fillet sheet cascades its 4× solver accuracy to the generated rails.
                        var reach = Math.Max(rail.Tolerance, 4 * Math.Min(flat.Body.Tolerance, tolerance));
                        var length = q.OffsetFrom(p).Dot(axis);
                        var radial = p.OffsetFrom(cylinder.Frame.Origin);
                        radial = radial.Subtract(axis.Scale(radial.Dot(axis)));
                        if (!(gap > roundoff && gap <= reach && length - height > 2 * reach) ||
                            Math.Abs(delta.Dot(axis)) > roundoff || roofDelta.Subtract(delta).Length > roundoff ||
                            q.OffsetFrom(p.Along(axis, length)).Length > roundoff ||
                            flat.Body.GetVertex(pVertex).Point.OffsetFrom(p).Length > roundoff ||
                            cylinder.Frame.ZAxis.Cross(axis).Length > CertifiedGeometry.Gamma(256) ||
                            !radial.TryGetLengthAndDirection(out var radius, out var normal) || Math.Abs(radius - cylinder.Radius) > roundoff ||
                            normal.Cross(flatPlane.Normal).Length > CertifiedGeometry.Gamma(256) ||
                            ReadCertifiedAnalyticSupport(wall, tolerance, cancellationToken).Surface is not CylinderSurface3d)
                            continue;
                        var connectors = flat.Body.GetFaceEdgeIds(flat.Face).Where(id =>
                        {
                            var edge = flat.Body.GetEdge(id);
                            return (edge.StartVertex == pVertex || edge.EndVertex == pVertex) &&
                                IsEdgeBetween(flat.Body, id, flat.Face, roundedFloor.Face, out _);
                        }).ToArray();
                        if (connectors is not [var connector] ||
                            !TryReadRoundedSlabSegment(flat.Body.GetEdge(connector), out var c, out var d) ||
                            d.OffsetFrom(c).Cross(delta).Length > roundoff * d.OffsetFrom(c).Length ||
                            !StraightRunOnLine(bottom.Guide, p, c, d, roundoff) || result is not null)
                            return null;
                        var lowerOnRound = roundedFirst ? bottom.Sources.First : bottom.Sources.Second;
                        var upperOnRound = roundedFirst ? top.Sources.First : top.Sources.Second;
                        if (lowerOnRound.Witness.Vertex != pVertex && lowerOnRound.Witness.Edge != connector || !upperOnRound.IsOnFace ||
                            !floorPair.Sections.Any(entry => entry.Coincident && entry.Section.Contacts.Values.Any(contact =>
                                IsMatchingStation(contact, bottom.Guide, connector, lowerEdge))))
                            continue;
                        if (!prepared.Any(related => related.First == (roundedFirst ? flat : (near.Body, slabCeiling)) &&
                            related.Second == (roundedFirst ? (near.Body, slabCeiling) : flat) && related.Sections.Any(entry =>
                                !entry.Coincident && entry.Section.Contacts.Values.Any(contact => IsMatchingStation(contact, top.Guide, null, upperEdge)))))
                            continue;
                        var parameter = Math.FusedMultiplyAdd(qParameter - pParameter, height / length, pParameter);
                        if (!(railInterval.Min < parameter && parameter < railInterval.Max) ||
                            rail.Curve.Evaluate(parameter).OffsetFrom(roof).Length > roundoff)
                            continue;
                        result = new(pair, section, roundedFirst, railId, pVertex, parameter, connector, lowerEdge,
                            upperEdge, bottom.Guide, top.Guide, p, roof, reach, roundoff);
                    }
                    return result;

                    bool IsMatchingStation(PreparedFaceContact station, Point3d guide, BrepEdgeId? expectedRound, BrepEdgeId expectedSlab)
                    {
                        var roundSide = roundedFirst ? station.Sources.First : station.Sources.Second;
                        var slabSide = roundedFirst ? station.Sources.Second : station.Sources.First;
                        return station.Guide.OffsetFrom(guide).Length <= roundoff && slabSide.Witness.Edge == expectedSlab &&
                            (expectedRound.HasValue ? roundSide.Witness.Edge == expectedRound : roundSide.IsOnFace);
                    }
                }
            }
        }
        return found;
    }

    private readonly record struct RoundedSlabPlane(PlanarSurface3d Chart, Vector3d Normal, double ChartGap);

    private static bool ReadRoundedSlabPlane(BrepFace face, out RoundedSlabPlane plane)
    {
        plane = default;
        var patch = face.Surface;
        if (face.OffsetDefinition is not null || !ReferenceEquals(patch, face.NurbsForm) ||
            patch is not { DegreeU: 1, DegreeV: 1, Weights.IsEmpty: true, ControlPoints.Length: 4 } ||
            !Brep.TryEnclosePlanarSideNormal(face, out _) ||
            (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(patch, relativeTolerance: 0)) is not { } support ||
            !ReadStripPlane(support, out var unit))
            return false;

        // The bilinear patch is a convex combination of the four corner lifts.
        var domain = patch.ActiveSurfaceBounds;
        var gap = 0d;
        for (var i = 0; i < patch.ControlPoints.Length; i++)
        {
            var uv = new Point2d(i < 2 ? domain.Min.X : domain.Max.X, (i & 1) == 0 ? domain.Min.Y : domain.Max.Y);
            gap = Math.Max(gap, SurfaceIntersections.BoundPlaneLift(support, uv, patch.ControlPoints[i]));
        }
        plane = new(support, unit.Normal, gap);
        return double.IsFinite(gap);
    }

    private static bool TryReadRoundedSlabSegment(BrepEdge edge, out Point3d start, out Point3d end)
    {
        if (TryReadLineSpan(edge, out start, out end))
            return true;
        if (edge.Curve is not BSplineCurve { Degree: 1, ControlPoints.Length: 2 } spline ||
            !spline.Weights.IsEmpty && !(spline.Weights[0] > 0 && spline.Weights[0] == spline.Weights[1]) ||
            !(spline.DomainStart <= edge.Interval.Min && edge.Interval.Min < edge.Interval.Max && edge.Interval.Max <= spline.DomainEnd))
            return false;
        start = spline.Evaluate(edge.Interval.Min);
        end = spline.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        return start.IsFinite && end.IsFinite && start != end;
    }

    private static bool IsEdgeBetween(Brep body, BrepEdgeId edge, BrepFaceId face, BrepFaceId? other, out BrepFaceId neighbor)
    {
        neighbor = default;
        var radial = body.GetRadialEdgeUses(edge);
        if (radial is not [var a, var b] || a.Face == b.Face || a.Face != face && b.Face != face)
            return false;
        neighbor = a.Face == face ? b.Face : a.Face;
        return !other.HasValue || neighbor == other.Value;
    }
}
