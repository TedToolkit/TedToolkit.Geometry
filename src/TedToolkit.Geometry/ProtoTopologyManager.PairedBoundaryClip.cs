namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private ProtoEdgeId ClipPairedOutsideSection(ProtoEdgeId id,
        IReadOnlyDictionary<(ImprintSource First, ImprintSource Second), List<(ProtoVertexId Vertex, int Definition)>> known,
        bool edgeOnly, CancellationToken cancellationToken)
    {
        var section = GetEdge(id);
        if (!HasSingleGuide(section) || !GetOverlappingEdges(id).IsEmpty || section.Definition is not { Sources: { } links } definition ||
            links.First.IsOnFace == links.Second.IsOnFace)
            return id;

        var faceIsFirst = links.First.IsOnFace;
        var open = faceIsFirst ? links.First : links.Second;
        var boundary = faceIsFirst ? links.Second : links.First;
        var openUv = faceIsFirst ? definition.FirstTrim : definition.SecondTrim;
        var boundaryUv = faceIsFirst ? definition.SecondTrim : definition.FirstTrim;
        if (open.Witness.Face is not { } openFace || boundary.Witness.Edge is not { } boundaryEdge ||
            boundary.Witness.Vertex.HasValue || openUv is not ICurve3d openTrace ||
            open.Body.GetFace(openFace).Plane is not { } openPlane)
            return id;
        if (boundary.Witness.Face is not { } boundaryFace)
            return edgeOnly ? ClipEdgeOnlyOutsideSection(id, section, open, boundary, openFace, openPlane, boundaryEdge,
                openTrace, definition.Tolerance, faceIsFirst, cancellationToken) : id;
        if (edgeOnly || boundaryUv is not ICurve3d boundaryTrace ||
            boundary.Body.GetFace(boundaryFace).Plane is not { } boundaryPlane ||
            !BooleanCapCleanupPair.ShareExactPlane(openPlane, boundaryPlane))
            return id;

        (EdgeSplit Split, bool KeepLower, ProtoVertexId Vertex, int Definition)? clipped;
        try
        {
            clipped = ReadClippedPart();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            // An unresolved classification or correspondence leaves the original section available.
            return id;
        }
        if (clipped is not { } edit)
            return id;

        var upper = ReplaceSplitEdge(id, edit.Split, edit.Vertex, edit.Definition);
        RemoveEdge(edit.KeepLower ? upper : id);
        return edit.KeepLower ? id : upper;

        (EdgeSplit Split, bool KeepLower, ProtoVertexId Vertex, int Definition)? ReadClippedPart()
        {
            var tolerance = definition.Tolerance;
            var stations = Classify(open.Body, openFace, openTrace, section.Interval).Intervals;
            if (stations.Length != 2 || !ReadOutsideTransition(stations[0], stations[1], out var keepLower))
                return null;
            var crossing = stations[1].Start;
            if (stations[0].End.Parameter != crossing.Parameter || crossing.Classification.Edge is not { } crossingEdge ||
                stations[0].End.Classification.Edge != crossingEdge)
                return null;

            // Only reuse a boundary pair that belongs to these exact incident faces and edges.
            var openKey = new ImprintSource(crossingEdge, null);
            var boundaryKey = new ImprintSource(boundaryEdge, null);
            var sourcePair = faceIsFirst ? (openKey, boundaryKey) : (boundaryKey, openKey);
            if (!known.TryGetValue(sourcePair, out var sites) ||
                !open.Body.GetFaceEdgeIds(openFace).Contains(crossingEdge) ||
                !boundary.Body.GetFaceEdgeIds(boundaryFace).Contains(boundaryEdge) ||
                (keepLower ? section.End : section.Start) is not { } discardedEnd || GetIncidentEdges(discardedEnd).Length < 2)
                return null;

            var margin = tolerance / 16;
            var source = open.Body.GetEdge(crossingEdge);
            var peer = boundary.Body.GetEdge(boundaryEdge);
            (ProtoVertexId Vertex, int Definition, ParameterInterval Retained)? match = null;
            foreach (var (vertex, index) in sites)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (vertex == section.Start || vertex == section.End)
                    continue;
                var contact = GetDefinitions(vertex)[index];
                if ((faceIsFirst ? contact.First : contact.Second) is not { } a ||
                    (faceIsFirst ? contact.Second : contact.First) is not { } b ||
                    !IsContactOf(a, open, crossingEdge) || !IsContactOf(b, boundary, boundaryEdge) ||
                    a.Witness.EdgeParameter is not { } sourceStation || !source.Interval.Contains(sourceStation) ||
                    b.Witness.EdgeParameter is not { } station || !peer.Interval.Contains(station) ||
                    !IsInterior(section.Interval, station) ||
                    (keepLower ? station > crossing.Parameter : station < crossing.Parameter))
                    continue;

                var retained = keepLower ? new ParameterInterval(section.Interval.Min, station) : new(station, section.Interval.Max);
                var debit = new ParameterInterval(station, crossing.Parameter);
                var cutSide = keepLower ? SplineKnotSide.Left : SplineKnotSide.Right;
                if (!CertifiedCurveSegments.TryGetPoint(section.Curve, station, cutSide, out var cutPoint) ||
                    !(UpperDistance(cutPoint, new(a.Witness.Point)) <= margin &&
                      UpperDistance(cutPoint, new(b.Witness.Point)) <= margin &&
                      UpperDistance(cutPoint, new(contact.Position)) <= margin) ||
                    !MatchesHeldStation(source, sourceStation, cutPoint, margin) ||
                    !MatchesHeldStation(peer, station, cutPoint, margin) ||
                    (debit.Length != 0 && (!section.Curve.TryGetLengthBounds(debit, margin, out var length, cancellationToken) || length.Upper > margin)) ||
                    !peer.Interval.Contains(retained.Min) || !peer.Interval.Contains(retained.Max) ||
                    !section.Curve.TryBoundCorrespondenceGap(retained, peer.Curve, retained, out var peerGap,
                        cancellationToken: cancellationToken) || peerGap > margin)
                    continue;
                if (match.HasValue)
                    return null;
                match = (vertex, index, retained);
            }

            if (match is not { } anchor ||
                !HasPairedClipLift(section.Curve, open.Body.GetFace(openFace).Surface, openPlane, openTrace, anchor.Retained, tolerance,
                    cancellationToken) ||
                !HasPairedClipLift(section.Curve, boundary.Body.GetFace(boundaryFace).Surface, boundaryPlane, boundaryTrace, anchor.Retained,
                    tolerance, cancellationToken) ||
                !IsOpen(Classify(open.Body, openFace, openTrace, anchor.Retained).Intervals) ||
                !IsOnBoundary(Classify(boundary.Body, boundaryFace, boundaryTrace, anchor.Retained).Intervals, boundaryEdge))
                return null;

            var cut = keepLower ? anchor.Retained.Max : anchor.Retained.Min;
            if (PrepareSplit(section, cut, cancellationToken, definitionEndFactor: 1) is not { } split ||
                CenterImprintSources(keepLower ? split.Lower : split.Upper) is not { } kept || kept.Definition is not { Sources: { } centered } info)
                return null;

            // Keep the opposing face owner and chart after resampling the witness on its edge.
            var edgeSource = faceIsFirst ? centered.Second : centered.First;
            var edgeWitness = edgeSource.Witness;
            var owned = edgeSource with
            {
                Witness = new(edgeWitness.Point, edgeWitness.Distance, edge: edgeWitness.Edge,
                    edgeParameter: edgeWitness.EdgeParameter, edgeSide: edgeWitness.EdgeSide, face: boundaryFace,
                    surfaceParameters: boundaryUv!.Evaluate(anchor.Retained.Midpoint)),
            };
            kept = kept with { Definition = info with { Sources = faceIsFirst ? new(centered.First, owned) : new(owned, centered.Second) } };
            return (keepLower ? split with { Lower = kept } : split with { Upper = kept }, keepLower, anchor.Vertex, anchor.Definition);
        }

        BrepFaceCurveClassification Classify(Brep body, BrepFaceId face, ICurve3d trace, ParameterInterval interval)
        {
            var uv = BrepCurveGeometry.ToBoundedSpline(trace, interval, definition.Tolerance);
            return body.ClassifyFaceCurve(face, new(body.GetFace(face).Surface, uv), definition.Tolerance, cancellationToken);
        }

        static bool IsContactOf(ProtoBoundaryContact candidate, ProtoBoundaryContact expected, BrepEdgeId edge) =>
            ReferenceEquals(candidate.Body, expected.Body) && candidate.Witness.Face == expected.Witness.Face && candidate.Witness.Edge == edge;

        static bool IsOnBoundary(ReadOnlySpan<BrepFaceCurveInterval> intervals, BrepEdgeId edge)
        {
            foreach (var span in intervals)
                if (span.Midpoint.Classification.Edge != edge)
                    return false;
            return !intervals.IsEmpty;
        }
    }

    private static bool HasPairedClipLift(ICurve3d guide, BSplineSurface form, PlanarSurface3d? plane, ICurve3d trace,
        ParameterInterval interval, double tolerance, CancellationToken cancellationToken)
    {
        if (plane is not null && (form.DegreeU != 1 || form.DegreeV != 1 ||
            form.ControlPoints.Length != 4 || !form.Weights.IsEmpty))
            return false;
        var deviation = plane is not null ? Brep.BoundEdgeTrimPlaneForm(plane, form) : 0;
        var room = ((RoundedInterval)tolerance).TightSubtract(deviation).Low;
        return room > 0 && double.IsFinite(room) && guide.TryBoundLiftGap(trace, form, out var gap, interval,
            resolution: room / 16, sufficientBound: room, cancellationToken: cancellationToken) &&
            ((RoundedInterval)gap).TightAdd(deviation).High <= tolerance;
    }

    private static bool MatchesHeldStation(BrepEdge edge, double parameter, RoundedVector3d cutPoint, double margin) =>
        CertifiedCurveSegments.TryGetPoint(edge.Curve, parameter, SplineKnotSide.Left, out var left) &&
        CertifiedCurveSegments.TryGetPoint(edge.Curve, parameter, SplineKnotSide.Right, out var right) &&
        UpperDistance(cutPoint, left) <= margin && UpperDistance(cutPoint, right) <= margin;

    private static bool ReadOutsideTransition(BrepFaceCurveInterval lower, BrepFaceCurveInterval upper, out bool keepLower)
    {
        keepLower = lower.Midpoint.Classification.Location == BrepFacePointLocation.Interior &&
            upper.Midpoint.Classification.Location == BrepFacePointLocation.Outside;
        return keepLower || (lower.Midpoint.Classification.Location == BrepFacePointLocation.Outside &&
            upper.Midpoint.Classification.Location == BrepFacePointLocation.Interior);
    }

    private static bool IsOpen(ReadOnlySpan<BrepFaceCurveInterval> intervals)
    {
        for (var i = 0; i < intervals.Length; i++)
        {
            var span = intervals[i];
            if (span.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                (i > 0 && span.Start.Classification.Location != BrepFacePointLocation.Interior) ||
                (i < intervals.Length - 1 && span.End.Classification.Location != BrepFacePointLocation.Interior))
                return false;
        }
        return !intervals.IsEmpty;
    }
}
