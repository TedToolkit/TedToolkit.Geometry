// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts find_or_create_proto_edge and the classified face-pair loop in boolean/topology_intersector/p2.rs.

namespace TedToolkit.Geometry;

internal readonly record struct ProtoFaceTrace(Brep Body, BrepFaceId Face, CurveOnSurface Trace);

internal readonly record struct ProtoFaceIntersectionResult(ReadOnlyMemory<ProtoEdgeId> Edges,
    ReadOnlyMemory<ProtoVertexId> IsolatedVertices, ProtoFaceId? CoincidentFace);

internal sealed partial class ProtoTopologyManager
{
    // The spatial curve and both lifts come from the same intersection and use its parameter chart.
    internal ProtoFaceIntersectionResult RelateFaceIntersection(ICurve3d curve, ProtoFaceTrace first, ProtoFaceTrace second,
        double tolerance, bool coincident = false, CancellationToken cancellationToken = default)
    {
        var prepared = PrepareFaceIntersection(curve, first, second, tolerance, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return ApplyFaceIntersection(prepared, (first.Body, first.Face), (second.Body, second.Face), tolerance, coincident, cancellationToken);
    }

    private static PreparedFaceIntersection PrepareFaceIntersection(ICurve3d curve, ProtoFaceTrace first, ProtoFaceTrace second,
        double tolerance, CancellationToken cancellationToken, ConicSectionForm? conic = null, bool refineTangencies = false) =>
        PrepareFaceIntersectionCore(curve, first, second, tolerance, cancellationToken, conic, refineTangencies);

    private static PreparedFaceIntersection PrepareProvedPositiveTangentFaceIntersection(ICurve3d curve, ProtoFaceTrace first,
        ProtoFaceTrace second, double tolerance, double firstLiftBound, double secondLiftBound, CancellationToken cancellationToken,
        ConicSectionForm? conic = null) =>
        PrepareFaceIntersectionCore(curve, first, second, tolerance, cancellationToken, conic, refineTangencies: false,
            firstLiftBound, secondLiftBound);

    private static PreparedFaceIntersection PrepareFaceIntersectionCore(ICurve3d curve, ProtoFaceTrace first, ProtoFaceTrace second,
        double tolerance, CancellationToken cancellationToken, ConicSectionForm? conic, bool refineTangencies,
        double firstPositiveLiftBound = 0, double secondPositiveLiftBound = 0, double exactSupportScale = 0)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(first.Body);
        ArgumentNullException.ThrowIfNull(second.Body);
        ArgumentNullException.ThrowIfNull(first.Trace);
        ArgumentNullException.ThrowIfNull(second.Trace);
        ValidateTolerance(tolerance, nameof(tolerance));
        var domain = new ParameterInterval(first.Trace.DomainStart, first.Trace.DomainEnd);
        if (!(domain.Length > 0 && double.IsFinite(domain.Length) && curve.DomainStart <= domain.Min &&
            domain.Max <= curve.DomainEnd && domain.Min == second.Trace.DomainStart && domain.Max == second.Trace.DomainEnd))
            throw new ArgumentException("The face traces must share a finite positive interval on the spatial curve.", nameof(second));

        var firstParts = first.Body.ClassifyFaceCurve(first.Face, first.Trace, tolerance, cancellationToken);
        var secondParts = second.Body.ClassifyFaceCurve(second.Face, second.Trace, tolerance, cancellationToken);
        var firstIntervals = firstParts.Intervals;
        var secondIntervals = secondParts.Intervals;
        if (refineTangencies)
        {
            if (BrepTangencyWitness.Refine(curve, first, (second.Body, second.Face), firstIntervals, tolerance, cancellationToken) is { } aRefined)
                firstIntervals = aRefined;
            if (BrepTangencyWitness.Refine(curve, second, (first.Body, first.Face), secondIntervals, tolerance, cancellationToken) is { } bRefined)
                secondIntervals = bRefined;
        }
        var resolution = 64 * (double.BitIncrement(1d) - 1) *
            Math.Max(domain.Length, Math.Max(Math.Abs(domain.Min), Math.Abs(domain.Max)));
        var cuts = ReadIntersectionCuts(firstIntervals, secondIntervals, first.Trace.ParameterCurve,
            second.Trace.ParameterCurve, resolution);
        var contacts = new Dictionary<FaceIntersectionStation, PreparedFaceContact>();
        var pieces = new List<PreparedFaceEdge>();
        var checkPairs = cuts.Count > 2 && tolerance > 0 && double.IsFinite(tolerance + tolerance) &&
            curve is LineSegment3d or Line3d or BSplineCurve { Degree: 2, ControlPoints.Length: 3, Weights.Length: 3 };
        var deferredShort = false;
        var a = 0;
        var b = 0;
        for (var i = 1; i < cuts.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var range = new ParameterInterval(cuts[i - 1], cuts[i]);
            var middle = range.Midpoint;
            while (middle >= firstIntervals[a].End.Parameter && a + 1 < firstIntervals.Length)
                a++;
            while (middle >= secondIntervals[b].End.Parameter && b + 1 < secondIntervals.Length)
                b++;
            var firstPart = firstIntervals[a];
            var secondPart = secondIntervals[b];
            var start = Collect(range.Min, SplineKnotSide.Right, firstPart, secondPart);
            var end = Collect(range.Max, SplineKnotSide.Left, firstPart, secondPart);
            if (start is not { } from || end is not { } to ||
                firstPart.Midpoint.Classification.Location is BrepFacePointLocation.Outside or BrepFacePointLocation.Vertex ||
                secondPart.Midpoint.Classification.Location is BrepFacePointLocation.Outside or BrepFacePointLocation.Vertex)
                continue;
            if (IsShortIntersection(curve, range, contacts[from].Guide, contacts[to].Guide, tolerance, cancellationToken))
            {
                // A short interval may still transfer a lower-dimensional witness to its neighbor.
                if (!checkPairs || firstPart.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                    secondPart.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                    !TryPickPairedEnd(contacts[from].Sources, contacts[to].Sources, out _))
                    continue;
                deferredShort = true;
            }

            var sources = ReadSources(middle, SplineKnotSide.Right, curve.Evaluate(middle), firstPart.Midpoint.Classification,
                secondPart.Midpoint.Classification);
            pieces.Add(new(range, from, to, sources));
        }

        if (checkPairs && pieces.Count > 1)
            ConnectPairedIntervals(curve, domain, tolerance + tolerance, pieces, contacts, cancellationToken);
        if (deferredShort)
            pieces.RemoveAll(piece => IsShortIntersection(curve, piece.Interval, contacts[piece.Start].Guide,
                contacts[piece.End].Guide, tolerance, cancellationToken));

        var trim1 = ReadParameterCurve(first.Trace.ParameterCurve);
        var trim2 = ReadParameterCurve(second.Trace.ParameterCurve);
        return new(curve, trim1, trim2, contacts, pieces, conic);

        FaceIntersectionStation? Collect(double parameter, SplineKnotSide side, BrepFaceCurveInterval firstPart,
            BrepFaceCurveInterval secondPart)
        {
            var x = ReadLocation(firstPart, parameter, resolution);
            var y = ReadLocation(secondPart, parameter, resolution);
            if (x.Location == BrepFacePointLocation.Outside || y.Location == BrepFacePointLocation.Outside)
                return null;
            var hasBreak = first.Trace.ParameterCurve.HasPointQueryBreak(parameter) ||
                second.Trace.ParameterCurve.HasPointQueryBreak(parameter);
            var key = new FaceIntersectionStation(parameter, hasBreak ? side : SplineKnotSide.Right);
            if (!contacts.ContainsKey(key))
            {
                var guide = curve.Evaluate(parameter, side);
                var sources = ReadSources(parameter, side, guide, x, y);
                var along1 = RunsAlongSeam(sources.First, firstPart.Midpoint.Classification, secondPart.Midpoint.Classification);
                var along2 = RunsAlongSeam(sources.Second, secondPart.Midpoint.Classification, firstPart.Midpoint.Classification);
                contacts.Add(key, new(guide, new(
                    sources.First with { RunsAlongSeam = along1 }, sources.Second with { RunsAlongSeam = along2 })));
            }
            return key;
        }

        ProtoEdgeSources ReadSources(double parameter, SplineKnotSide side, Point3d guide, BrepFaceUvClassification x,
            BrepFaceUvClassification y) => new(ReadTraceContact(first, x, parameter, side, guide, tolerance, firstPositiveLiftBound, exactSupportScale),
                ReadTraceContact(second, y, parameter, side, guide, tolerance, secondPositiveLiftBound, exactSupportScale));
    }

    // solidcore-kernel/src/intersect/curve_class/p3.rs::cleanup_and_validate (#30044).
    // A strict dimension preference on one side selects the same endpoint on the tied side.
    private static bool TryPickPairedEnd(ProtoEdgeSources start, ProtoEdgeSources end, out bool keepStart)
    {
        var first = Dimension(start.First) - Dimension(end.First);
        var second = Dimension(start.Second) - Dimension(end.Second);
        keepStart = (first != 0 ? first : second) < 0;
        return (first == 0) != (second == 0);

        static int Dimension(ProtoBoundaryContact contact) =>
            contact.Witness.Vertex.HasValue ? 0 : contact.Witness.Edge.HasValue ? 1 : 2;
    }

    // p2.rs::connect_intervals and p5.rs::extract_homogenized keep the full parameter
    // interval for extraction. Only the endpoint classification takes the matched pair.
    private static void ConnectPairedIntervals(ICurve3d curve, ParameterInterval domain, double band,
        List<PreparedFaceEdge> pieces, Dictionary<FaceIntersectionStation, PreparedFaceContact> contacts,
        CancellationToken cancellationToken)
    {
        var count = 1;
        for (var i = 1; i < pieces.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var left = pieces[count - 1];
            var right = pieces[i];
            // Both interiors must survive the two classifications. Never bridge a trim gap,
            // a positional break or an edge run requiring the separate coincidence rules.
            if (left.End == right.Start && left.Sources.First.IsOnFace && left.Sources.Second.IsOnFace &&
                right.Sources.First.IsOnFace && right.Sources.Second.IsOnFace)
            {
                var range = new ParameterInterval(left.Interval.Min, right.Interval.Max);
                if (left.Interval.Min == domain.Min && CanConnect(left, out var keepStart))
                {
                    if (!keepStart)
                        contacts[left.Start] = contacts[left.Start] with { Sources = contacts[left.End].Sources };
                    contacts.Remove(left.End);
                    pieces[count - 1] = right with { Interval = range, Start = left.Start };
                    continue;
                }
                if (CanConnect(right, out keepStart) && (!keepStart || right.Interval.Max == domain.Max))
                {
                    if (keepStart)
                        contacts[right.End] = contacts[right.End] with { Sources = contacts[right.Start].Sources };
                    contacts.Remove(right.Start);
                    pieces[count - 1] = left with { Interval = range, End = right.End };
                    continue;
                }
            }
            pieces[count++] = right;
        }
        pieces.RemoveRange(count, pieces.Count - count);

        bool CanConnect(PreparedFaceEdge piece, out bool keepStart)
        {
            var start = contacts[piece.Start];
            var end = contacts[piece.End];
            if (!TryPickPairedEnd(start.Sources, end.Sources, out keepStart))
                return false;

            // curve/line.rs::is_degenerate compares the length strictly.
            var tolerance = Math.Max(band, Line3d.EffectiveZero);
            if (curve is LineSegment3d segment)
                return segment.End.OffsetFrom(segment.Start).Length * piece.Interval.Length < tolerance;
            if (curve is Line3d line)
                return line.Direction.Length * piece.Interval.Length < tolerance;

            // curve/ellipse/p2.rs::is_degenerate_on_interval rejects a wide chord before
            // testing the whole positive-weight rational segment's control hull.
            var zero = Line3d.EffectiveZero * (1 + Math.Max(start.Guide.MaximumMagnitude, end.Guide.MaximumMagnitude));
            var limit = Math.Max(band, 2 * zero);
            if (start.Guide.OffsetFrom(end.Guide).LengthSquared >= limit * limit ||
                curve is not BSplineCurve arc || !arc.TryGetAnalyticGeometry(out var shape) || shape is not CircularArc3d)
                return false;
            try
            {
                var part = arc.Extract(piece.Interval);
                foreach (var weight in part.Weights)
                    if (!(weight > 0 && double.IsFinite(weight)))
                        return false;
                var bounds = Bounds3d.Empty;
                foreach (var point in part.ControlPoints)
                    bounds = bounds.Include(point);
                return bounds.Size.Length < Math.Max(band, Line3d.EffectiveZero * (1 + bounds.MaximumMagnitude));
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }
    }

    private ProtoFaceIntersectionResult ApplyFaceIntersection(PreparedFaceIntersection prepared, (Brep Body, BrepFaceId Face) first,
        (Brep Body, BrepFaceId Face) second, double tolerance, bool coincident, CancellationToken cancellationToken)
    {
        var curve = prepared.Curve;
        var bound = new Dictionary<FaceIntersectionStation, (ProtoVertexId Vertex, int Definition)>();
        foreach (var (station, contact) in prepared.Contacts)
        {
            var position = contact.Sources.First.Witness.Point.Midpoint(contact.Sources.Second.Witness.Point);
            var match = FindOrAddIntersectionVertex(position, contact.RoundedSlabTolerance ?? tolerance, contact.Sources.First, contact.Sources.Second,
                (curve, station.Parameter), cancellationToken);
            if (match is { } placed)
                bound.Add(station, (placed.Vertex, placed.Definition));
        }

        var related = new List<ProtoEdgeId>();
        var usedEdges = new HashSet<ProtoEdgeId>();
        var usedVertices = new HashSet<ProtoVertexId>();
        foreach (var piece in prepared.Pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!bound.TryGetValue(piece.Start, out var start) || !bound.TryGetValue(piece.End, out var end))
                continue;
            var pieceTolerance = piece.RoundedSlabTolerance ?? tolerance;
            var candidate = new ProtoEdge(curve, piece.Interval, start.Vertex, end.Vertex)
            {
                StartDefinition = start.Definition,
                EndDefinition = end.Definition,
                Tolerance = pieceTolerance,
                Definition = new(pieceTolerance, piece.Sources, prepared.FirstTrim, prepared.SecondTrim)
                {
                    Conic = prepared.Conic,
                    HeldTangentBaseRim = piece.HeldTangentBaseRim,
                },
            };
            var found = FindOrAddEdge(candidate, cancellationToken);
            if (piece.RoundedSlabTolerance.HasValue)
                NoteRoundedSlabMate(found.Edge, candidate, pieceTolerance);
            if (found.IsNew && (piece.Sources.First.Witness.Edge.HasValue || piece.Sources.Second.Witness.Edge.HasValue))
                RelateSourceOverlaps(found.Edge, candidate, piece.Sources);
            if (usedEdges.Add(found.Edge))
                related.Add(found.Edge);
            usedVertices.Add(start.Vertex);
            usedVertices.Add(end.Vertex);
        }

        ProtoFaceId? relation = null;
        if (coincident && related.Count > 0)
        {
            relation = FindOrAddCoincidentFace(first, second);
            foreach (var edge in related)
                RelateCoincidentFace(edge, relation.Value);
        }
        var isolated = bound.Values.Select(item => item.Vertex).Where(id => !usedVertices.Contains(id)).Distinct().ToArray();
        return new(related.ToArray(), isolated, relation);
    }

    private static List<double> ReadIntersectionCuts(ReadOnlySpan<BrepFaceCurveInterval> first,
        ReadOnlySpan<BrepFaceCurveInterval> second, BSplineCurve firstTrace, BSplineCurve secondTrace, double resolution)
    {
        var min = first[0].Start.Parameter;
        var max = first[^1].End.Parameter;
        var source = new SortedSet<double> { min };
        foreach (var interval in first)
            source.Add(interval.End.Parameter);
        foreach (var interval in second)
            source.Add(interval.End.Parameter);
        var cuts = new List<double>(source.Count);
        foreach (var cut in source)
        {
            if (cuts.Count == 0 || cut - cuts[^1] > resolution)
            {
                cuts.Add(cut);
                continue;
            }
            if (cut == max || IsBreak(cut))
            {
                if (cuts[^1] == min || IsBreak(cuts[^1]))
                    cuts.Add(cut);
                else
                    cuts[^1] = cut;
            }
        }
        return cuts;

        bool IsBreak(double parameter) => firstTrace.HasPointQueryBreak(parameter) || secondTrace.HasPointQueryBreak(parameter);
    }

    private static BrepFaceUvClassification ReadLocation(BrepFaceCurveInterval interval, double parameter, double resolution)
    {
        var start = Math.Abs(parameter - interval.Start.Parameter);
        var end = Math.Abs(parameter - interval.End.Parameter);
        if (Math.Min(start, end) > resolution)
            return interval.Midpoint.Classification;
        return start <= end ? interval.Start.Classification : interval.End.Classification;
    }

    private static ProtoBoundaryContact ReadTraceContact(ProtoFaceTrace face, BrepFaceUvClassification location, double parameter,
        SplineKnotSide side, Point3d guide, double tolerance, double positiveLiftBound, double exactSupportScale)
    {
        var uv = face.Trace.EvaluateUv(parameter, side);
        var lifted = face.Trace.Evaluate(parameter, side);
        return ReadFaceContact(face.Body, face.Face, location, uv, lifted, guide, tolerance, positiveLiftBound, exactSupportScale);
    }

    private static ProtoBoundaryContact ReadFaceContact(Brep body, BrepFaceId face, BrepFaceUvClassification location, Point2d uv,
        Point3d lifted, Point3d guide, double tolerance, double positiveLiftBound = 0, double exactSupportScale = 0)
    {
        var deviation = lifted.OffsetFrom(guide).Length;
        if (!(deviation <= tolerance) && !FitsProvedPositiveStation(lifted, 0, exactSupportScale))
            throw new ArithmeticException("The face trace and spatial intersection disagree at a classified station.");
        var hit = new BrepClosestPoint(lifted, deviation, face: face, surfaceParameters: uv);
        if (location.Vertex is { } vertex)
        {
            var point = body.GetVertex(vertex).Point;
            hit = new(point, point.OffsetFrom(guide).Length, vertex: vertex, face: face, surfaceParameters: uv);
        }
        else if (location.Edge is { } id)
        {
            var edge = body.GetEdge(id);
            if (body.ClosestPointOnEdge(id, guide, 0) is not { } foot ||
                foot.Distance > tolerance + edge.Tolerance && !FitsProvedPositiveStation(foot.Point, edge.Tolerance))
                throw new ArithmeticException("The intersection cannot be placed on the classified edge.");
            hit = new(foot.Point, foot.Distance, edge: id, edgeParameter: foot.EdgeParameter, edgeSide: foot.EdgeSide,
                face: face, surfaceParameters: uv);
        }
        return new(body, hit, SourceTolerance: tolerance);

        bool FitsProvedPositiveStation(Point3d witness, double incidentZone, double supportScale = 0)
        {
            // An exactly registered support can evaluate near the origin after cancellation at the patch scale.
            // The independently computed edge foot and the WR-510 station use their own coordinate scales.
            if (!(double.IsFinite(positiveLiftBound) && positiveLiftBound > tolerance) ||
                !CurveGapQueries.TryBoundPointDistance(witness, guide, out var gap))
                return false;
            var proofReach = ((RoundedInterval)positiveLiftBound).TightAdd(incidentZone).High;
            var scale = Math.Max(supportScale, Math.Max(witness.MaximumMagnitude, guide.MaximumMagnitude));
            return gap <= proofReach && CoincidenceTolerance.IsWithinContact(gap, tolerance + incidentZone, scale);
        }
    }

    private static bool IsShortIntersection(ICurve3d curve, ParameterInterval range, Point3d start, Point3d end,
        double tolerance, CancellationToken cancellationToken) =>
        start.OffsetFrom(end).Length <= tolerance &&
        curve.TryGetLengthBounds(range, tolerance, out var length, cancellationToken) && length.Upper <= tolerance;

    private static bool RunsAlongSeam(ProtoBoundaryContact end, BrepFaceUvClassification middle, BrepFaceUvClassification otherMiddle)
    {
        if (otherMiddle.Location != BrepFacePointLocation.Interior || end.Witness.Edge is not { } id || middle.Edge != id)
            return false;
        var uses = end.Body.GetRadialEdgeUses(id);
        if (uses.Length < 2)
            return false;
        foreach (var use in uses[1..])
            if (use.Face != uses[0].Face)
                return false;
        return true;
    }

    private static ICurve2d ReadParameterCurve(BSplineCurve curve)
    {
        if (curve.Weights.IsEmpty)
        {
            var points = new Point2d[curve.ControlPoints.Length];
            for (var i = 0; i < points.Length; i++)
                points[i] = new(curve.ControlPoints[i].X, curve.ControlPoints[i].Y);
            return new BSplineCurve2d(curve.Degree, points, curve.Knots);
        }
        var homogeneous = curve.ToHomogeneousCurve();
        var controls = new HomogeneousPoint2d[homogeneous.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var point = homogeneous.ControlPoints[i];
            controls[i] = new(new(point.Numerator.X, point.Numerator.Y), point.Weight);
        }
        return new HomogeneousBSplineCurve2d(curve.Degree, controls, curve.Knots);
    }

    private ProtoFaceId FindOrAddCoincidentFace((Brep Body, BrepFaceId Face) first, (Brep Body, BrepFaceId Face) second)
    {
        for (var i = 0; i < _coincidentFaces.Count; i++)
        {
            var face = _coincidentFaces[i];
            if (face.First == first && face.Second == second)
                return new(i);
        }
        return AddCoincidentFace(first, second);
    }

    private void RelateSourceOverlaps(ProtoEdgeId id, ProtoEdge candidate, ProtoEdgeSources sources)
    {
        for (var i = 0; i < _edges.Count; i++)
        {
            var otherId = new ProtoEdgeId(i);
            if (otherId == id || _edges[i] is not { } other)
                continue;
            if (Overlaps(other.PrimaryCurve, other.Tolerance))
            {
                RelateOverlappingEdges(id, otherId);
                continue;
            }
            foreach (var definition in other.OtherCurves.Span)
                if (Overlaps(definition, other.Tolerance))
                {
                    RelateOverlappingEdges(id, otherId);
                    break;
                }
        }

        bool Overlaps(ProtoEdgeCurve other, double edgeTolerance)
        {
            if (other.Definition?.Sources is not { } source || !sources.IsSameAs(source))
                return false;
            try
            {
                if (ReadEnds(candidate.Guide) is not { } a || ReadEnds(other) is not { } b)
                    return false;
                var tolerance = Math.Max(candidate.Tolerance, other.Definition?.Tolerance ?? edgeTolerance);
                // An endpoint inside the other run provides an overlap candidate for later source reclassification.
                return ReadInteriorDrop(candidate.Curve, candidate.Interval, b.Start, tolerance).HasValue ||
                    ReadInteriorDrop(candidate.Curve, candidate.Interval, b.End, tolerance).HasValue ||
                    ReadInteriorDrop(other.Curve, other.Interval, a.Start, tolerance).HasValue ||
                    ReadInteriorDrop(other.Curve, other.Interval, a.End, tolerance).HasValue;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }
    }

    private readonly record struct FaceIntersectionStation(double Parameter, SplineKnotSide Side);
    private readonly record struct PreparedFaceContact(Point3d Guide, ProtoEdgeSources Sources)
    {
        internal double? RoundedSlabTolerance { get; init; }
    }

    private readonly record struct PreparedFaceEdge(ParameterInterval Interval, FaceIntersectionStation Start,
        FaceIntersectionStation End, ProtoEdgeSources Sources)
    {
        internal double? RoundedSlabTolerance { get; init; }
        internal HeldTangentBaseRimEndpoint? HeldTangentBaseRim { get; init; }
    }
    private sealed record PreparedFaceIntersection(ICurve3d Curve, ICurve2d FirstTrim, ICurve2d SecondTrim,
        Dictionary<FaceIntersectionStation, PreparedFaceContact> Contacts, List<PreparedFaceEdge> Pieces, ConicSectionForm? Conic = null);
}
