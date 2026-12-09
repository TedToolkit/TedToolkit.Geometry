namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private ProtoEdgeId ClipEdgeOnlyOutsideSection(ProtoEdgeId id, ProtoEdge section, ProtoBoundaryContact open,
        ProtoBoundaryContact peer, BrepFaceId faceId, PlanarSurface3d plane, BrepEdgeId peerId, ICurve3d openUv,
        double tolerance, bool openIsFirst, CancellationToken cancellationToken)
    {
        EdgeOnlyBoundaryEdit? candidate;
        try
        {
            candidate = ReadEdit();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return id;
        }
        if (candidate is not { } edit)
            return id;

        // The read-only preflight uses the same vertex selection as registration.
        if (FindOrAddIntersectionVertex(edit.Position, tolerance, edit.Sources.First, edit.Sources.Second,
                (section.Curve, edit.Station), cancellationToken) is not { IsNew: true } contact)
            throw new InvalidOperationException("The prepared boundary crossing no longer has a unique new vertex.");
        var upper = ReplaceSplitEdge(id, edit.Split, contact.Vertex, contact.Definition);
        RemoveEdge(edit.KeepLower ? upper : id);
        return edit.KeepLower ? id : upper;

        EdgeOnlyBoundaryEdit? ReadEdit()
        {
            if (ReferenceEquals(open.Body, peer.Body))
                return null;
            var support = open.Body.GetFace(faceId);
            var partition = Classify(section.Interval).Intervals;
            if (partition.Length != 2 || !ReadOutsideTransition(partition[0], partition[1], out var keepLower))
                return null;
            var crossing = partition[1].Start;
            var station = crossing.Parameter;
            if (partition[0].End.Parameter != station || crossing.Classification.Edge is not { } openId ||
                partition[0].End.Classification.Edge != openId || !open.Body.GetFaceEdgeIds(faceId).Contains(openId) ||
                (keepLower ? section.End : section.Start) is not { } oldEnd || GetIncidentEdges(oldEnd).Length < 2 ||
                !IsInterior(section.Interval, station))
                return null;

            var source = open.Body.GetEdge(openId);
            var other = peer.Body.GetEdge(peerId);
            var side = keepLower ? SplineKnotSide.Left : SplineKnotSide.Right;
            var world = section.Curve.Evaluate(station, side);
            var roundoff = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(256) * (1 + world.MaximumMagnitude));
            if (!(roundoff > 0 && double.IsFinite(roundoff)) ||
                open.Body.ClosestPointOnEdge(openId, world, 0) is not { EdgeParameter: { } sourceStation } foot ||
                peer.Body.ClosestPointOnEdge(peerId, world, 0) is not { EdgeParameter: { } peerStation } otherFoot ||
                peerStation != station || !IsInterior(source.Interval, sourceStation) || !IsInterior(other.Interval, station) ||
                !CertifiedCurveSegments.TryGetPoint(section.Curve, station, side, out var cutPoint) ||
                !MatchesHeldStation(source, sourceStation, cutPoint, roundoff) ||
                !MatchesHeldStation(other, station, cutPoint, roundoff) ||
                !HasTransverseBoundaryDirections(source, sourceStation, other, station, plane))
                return null;

            var keptRange = keepLower ? new ParameterInterval(section.Interval.Min, station) : new(station, section.Interval.Max);
            if (!other.Interval.Contains(keptRange.Min) || !other.Interval.Contains(keptRange.Max) ||
                !section.Curve.TryBoundCorrespondenceGap(keptRange, other.Curve, keptRange, out var peerGap,
                    cancellationToken: cancellationToken) || !(peerGap <= roundoff) ||
                !IsOpen(Classify(keptRange).Intervals) ||
                !HasPairedClipLift(section.Curve, support.Surface, plane, openUv, keptRange, tolerance, cancellationToken) ||
                !HasClipRadialLifts(section.Curve, peer.Body, peerId, keptRange, tolerance, cancellationToken) ||
                !ClearsClipStations(open.Body, openId, source, sourceStation, cutPoint, tolerance, cancellationToken) ||
                !ClearsClipStations(peer.Body, peerId, other, station, cutPoint, tolerance, cancellationToken) ||
                !ClearsClipAliases(id, (open.Body, openId, sourceStation), (peer.Body, peerId, station),
                    cutPoint, tolerance, cancellationToken))
                return null;

            var uv = crossing.SurfaceParameters;
            var lifted = support.Surface.Evaluate(uv.X, uv.Y);
            var a = ReadFaceContact(open.Body, faceId, crossing.Classification, uv, lifted, world, tolerance);
            if (a.Witness.Edge != openId || a.Witness.EdgeParameter != sourceStation ||
                !(UpperDistance(cutPoint, new(a.Witness.Point)) <= roundoff) ||
                !(UpperDistance(cutPoint, new(otherFoot.Point)) <= roundoff))
                return null;
            var b = peer with { Witness = otherFoot };
            var sources = openIsFirst ? new ProtoEdgeSources(a, b) : new(b, a);
            var position = foot.Point.Midpoint(otherFoot.Point);
            if (!(UpperDistance(cutPoint, new(position)) <= roundoff) || IsCoincidentLineCrossing(sources.First, sources.Second) ||
                PrepareSplit(section, station, cancellationToken, definitionEndFactor: 1) is not { } split ||
                CenterImprintSources(keepLower ? split.Lower : split.Upper) is not { } kept)
                return null;

            var centered = kept.Definition!.Value.Sources!.Value;
            var keptPeer = openIsFirst ? centered.Second : centered.First;
            if (keptPeer.Witness.Face.HasValue || keptPeer.Witness.Edge != peerId ||
                keptPeer.Witness.EdgeParameter is not { } centeredStation ||
                !(keptRange.Min < centeredStation && centeredStation < keptRange.Max))
                return null;
            var crossingGuide = (section.Curve, station);
            var region = ReadCrossingRegion(position, tolerance, sources.First, sources.Second, crossingGuide, cancellationToken);
            var within = FindVertex(position, tolerance, region, cancellationToken);
            if (FindVertexHoldingCrossing(position, sources.First, sources.Second, within, cancellationToken).HasValue)
                return null;
            return new(keepLower ? split with { Lower = kept } : split with { Upper = kept }, keepLower, station, position, sources);

            BrepFaceCurveClassification Classify(ParameterInterval range)
            {
                var trace = BrepCurveGeometry.ToBoundedSpline(openUv, range, tolerance);
                return open.Body.ClassifyFaceCurve(faceId, new(support.Surface, trace), tolerance, cancellationToken);
            }
        }
    }

    private static bool HasClipRadialLifts(ICurve3d guide, Brep body, BrepEdgeId id, ParameterInterval range,
        double tolerance, CancellationToken cancellationToken)
    {
        var uses = body.GetRadialEdgeUses(id);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face)
            return false;
        foreach (var use in uses)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = body.GetFace(use.Face);
            if (face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.OffsetDefinition is not null)
                return false;
            var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
            if (trim.Edge != id || trim.ParameterCurve is not { } trace ||
                !HasPairedClipLift(guide, face.Surface, face.Plane, trace, range, tolerance, cancellationToken))
                return false;
        }
        return true;
    }

    private static bool HasTransverseBoundaryDirections(BrepEdge open, double atOpen, BrepEdge peer, double atPeer,
        PlanarSurface3d plane)
    {
        if (!ReadTangents(open, atOpen, out var a, out var b) || !ReadTangents(peer, atPeer, out var c, out var d))
            return false;
        var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
        var orientation = a.Cross(c).Dot(normal);
        var sign = orientation.Low > 0 ? 1 : orientation.High < 0 ? -1 : 0;
        return sign != 0 && (b.Cross(c).Dot(normal) * sign).Low > 0 &&
            (a.Cross(d).Dot(normal) * sign).Low > 0 && (b.Cross(d).Dot(normal) * sign).Low > 0;

        static bool ReadTangents(BrepEdge edge, double station, out RoundedVector3d left, out RoundedVector3d right)
        {
            left = right = default;
            if (!CertifiedCurveSegments.TryRead(edge.Curve, new(edge.Interval.Min, station), false, 0, out var lower) ||
                !CertifiedCurveSegments.TryRead(edge.Curve, new(station, edge.Interval.Max), false, 0, out var upper) ||
                lower.Count == 0 || upper.Count == 0 || lower[^1].Length < 2 || upper[0].Length < 2)
                return false;
            left = Difference(lower[^1][^2], lower[^1][^1]);
            right = Difference(upper[0][0], upper[0][1]);
            return left.IsFinite && right.IsFinite;
        }

        // The omitted Bézier degree, parameter width, and rational denominator are positive.
        static RoundedVector3d Difference(RoundedSplineControl a, RoundedSplineControl b) =>
            new RoundedVector3d(b.X, b.Y, b.Z) * a.Weight - new RoundedVector3d(a.X, a.Y, a.Z) * b.Weight;
    }

    private bool ClearsClipStations(Brep owner, BrepEdgeId id, BrepEdge edge, double station, RoundedVector3d cut,
        double tolerance, CancellationToken cancellationToken)
    {
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
            !IsClear(edge.Interval.Min, owner.GetVertex(start).Tolerance) ||
            !IsClear(edge.Interval.Max, owner.GetVertex(end).Tolerance))
            return false;
        foreach (var vertex in VertexIds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var definition in GetDefinitions(vertex))
                if (!IsClearContact(definition.First, definition.Tolerance) || !IsClearContact(definition.Second, definition.Tolerance))
                    return false;
        }
        return true;

        bool IsClearContact(ProtoBoundaryContact? contact, double reach) =>
            contact is not { } item || !ReferenceEquals(item.Body, owner) || item.Witness.Edge != id ||
            (item.Witness.EdgeParameter is { } at && double.IsFinite(at) && IsClear(edge.Interval.Clamp(at), reach));

        bool IsClear(double at, double reach)
        {
            // Exclude both the clock and geometric snapping rules of boundary materialization.
            var low = Math.Min(station, at);
            var high = Math.Max(station, at);
            var resolution = 1.2e-8 * (1 + Math.Max(Math.Abs(low), Math.Abs(high)));
            var limit = Math.Max(tolerance, Math.Max(reach, edge.Tolerance));
            return high > low + resolution && low < high - resolution &&
                CertifiedCurveSegments.TryGetPoint(edge.Curve, at, SplineKnotSide.Right, out var point) &&
                (point - cut).ScaledLength().Low > limit;
        }
    }

    private bool ClearsClipAliases(ProtoEdgeId current, (Brep Body, BrepEdgeId Edge, double Station) first,
        (Brep Body, BrepEdgeId Edge, double Station) second, RoundedVector3d cut, double tolerance,
        CancellationToken cancellationToken)
    {
        for (var i = 0; i < _edges.Count; ++i)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == current.Index || _edges[i] is not { } candidate)
                continue;
            if (!Clears(candidate, candidate.PrimaryCurve))
                return false;
            foreach (var alternate in candidate.OtherCurves.Span)
                if (!Clears(candidate, alternate))
                    return false;
        }
        return true;

        bool Clears(ProtoEdge owner, ProtoEdgeCurve candidate)
        {
            if (candidate.Definition is not { Sources: { } sources } definition)
                return true;
            return ClearsSource(sources.First) && ClearsSource(sources.Second);

            bool ClearsSource(ProtoBoundaryContact contact)
            {
                var rail = UsesRail(contact, first) ? first : UsesRail(contact, second) ? second : default;
                if (rail.Body is null)
                    return true;
                var edge = rail.Body.GetEdge(rail.Edge);
                if (EndpointStations(owner.Start, rail.Body, rail.Edge, edge) is not { } start ||
                    EndpointStations(owner.End, rail.Body, rail.Edge, edge) is not { } end ||
                    !(Math.Max(start.Max, end.Max) < rail.Station || Math.Min(start.Min, end.Min) > rail.Station))
                    return false;
                var reach = Math.Max(Math.Max(tolerance, owner.Tolerance),
                    Math.Max(definition.Tolerance, contact.SourceTolerance ?? 0));
                var margin = ((RoundedInterval)reach).TightAdd(edge.Tolerance).High;
                return IsApart(candidate.Curve, candidate.Interval, margin, 0);
            }
        }

        static bool UsesRail(ProtoBoundaryContact contact, (Brep Body, BrepEdgeId Edge, double Station) rail) =>
            ReferenceEquals(contact.Body, rail.Body) && contact.Witness.Edge == rail.Edge;

        ParameterInterval? EndpointStations(ProtoVertexId? endpoint, Brep body, BrepEdgeId id, BrepEdge edge)
        {
            if (endpoint is not { } vertex)
                return null;
            var lower = double.PositiveInfinity;
            var upper = double.NegativeInfinity;
            // A section vertex can select any materialized contact on the held source edge.
            foreach (var definition in GetDefinitions(vertex))
            {
                if (!Add(definition.First) || !Add(definition.Second))
                    return null;
            }
            return lower <= upper ? new(lower, upper) : null;

            bool Add(ProtoBoundaryContact? candidate)
            {
                if (candidate is not { } contact || !ReferenceEquals(contact.Body, body))
                    return true;
                var witness = contact.Witness;
                if (witness.Edge == id)
                {
                    if (witness.EdgeParameter is not { } at || !double.IsFinite(at) ||
                        !edge.Interval.Contains(at, 1.2e-8 * (1 + Math.Abs(at))))
                        return false;
                    Include(edge.Interval.Clamp(at));
                }
                if (witness.Vertex is { } original)
                {
                    if (edge.StartVertex == original)
                        Include(edge.Interval.Min);
                    if (edge.EndVertex == original)
                        Include(edge.Interval.Max);
                }
                return true;
            }

            void Include(double at)
            {
                lower = Math.Min(lower, at);
                upper = Math.Max(upper, at);
            }
        }

        bool IsApart(ICurve3d curve, ParameterInterval range, double margin, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var clampedTrace = curve as CurveOnSurface;
            var enclosed = clampedTrace is not null
                ? clampedTrace.TryEncloseClampedImage(range, out var hull)
                : CurveGapQueries.TryEncloseCurve(curve, range, out hull);
            if (enclosed && (hull - cut).ScaledLength().Low > margin)
                return true;
            if (!enclosed && clampedTrace is not { UsesStoredUv: false, ContinuesEndSpans: false })
                return false;
            var middle = range.Midpoint;
            return depth < 12 && range.Min < middle && middle < range.Max &&
                IsApart(curve, new(range.Min, middle), margin, depth + 1) &&
                IsApart(curve, new(middle, range.Max), margin, depth + 1);
        }
    }

    private sealed record EdgeOnlyBoundaryEdit(EdgeSplit Split, bool KeepLower, double Station, Point3d Position,
        ProtoEdgeSources Sources);
}
