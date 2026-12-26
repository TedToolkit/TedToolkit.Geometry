// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the face intersection and both-chart classification path in topology/face/p3.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    internal ProtoFaceIntersectionResult IntersectFacePair((Brep Body, BrepFaceId Face) first,
        (Brep Body, BrepFaceId Face) second, double tolerance, CancellationToken cancellationToken = default)
    {
        var prepared = PrepareFacePair(first, second, tolerance, cancellationToken);
        return ApplyFacePair(prepared, tolerance, cancellationToken);
    }

    private static PreparedFacePair PrepareFacePair((Brep Body, BrepFaceId Face) first,
        (Brep Body, BrepFaceId Face) second, double tolerance, CancellationToken cancellationToken, bool useAuthoredEdgeTraversal = false,
        bool suppressPlanarStripCrossings = false, HashSet<(BrepEdgeId First, BrepEdgeId Second)>? linePairs = null,
        bool preferRegularRuledSections = false)
    {
        ArgumentNullException.ThrowIfNull(first.Body);
        ArgumentNullException.ThrowIfNull(second.Body);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var a = ReadOperand(first);
        var b = ReadOperand(second);
        var sections = new List<(PreparedFaceIntersection Section, bool Coincident)>();
        var points = new List<ProtoEdgeSources>();
        var planeA = a.Face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(a.Face.Surface, relativeTolerance: 0);
        var planeB = b.Face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(b.Face.Surface, relativeTolerance: 0);
        if (suppressPlanarStripCrossings && (planeA is null || planeB is null))
        {
            var capA = planeA ?? a.Body.TryReadBooleanCylinderCapPlane(a.Id, tolerance, cancellationToken);
            var capB = planeB ?? b.Body.TryReadBooleanCylinderCapPlane(b.Id, tolerance, cancellationToken);
            if (capA is not null && capB is not null)
                (planeA, planeB) = (capA, capB);
            else if (b.Face.SurfaceLabel is CylinderFaceLabel)
                planeA = capA;
            else if (a.Face.SurfaceLabel is CylinderFaceLabel)
                planeB = capB;
        }
        if (planeA is not null && planeB is not null)
        {
            var hit = SurfaceIntersections.IntersectPlanes(planeA, a.Domain, planeB, b.Domain, tolerance);
            if (suppressPlanarStripCrossings && hit.Kind != PlanePlaneIntersectionKind.None && !hit.SupportingPlanesCoincident &&
                a.Face.ProceduralBlend is null && a.Face.ProceduralSweep is null &&
                b.Face.ProceduralBlend is null && b.Face.ProceduralSweep is null &&
                IsCrossingInsidePlanarStrip(first, planeA, second, planeB, cancellationToken))
                return new(first, second, sections, points);
            if (hit.Kind == PlanePlaneIntersectionKind.Point)
                PreparePoint(hit.Vertices[0]);
            else if (hit.Kind != PlanePlaneIntersectionKind.None && hit.SupportingPlanesCoincident)
            {
                var certified = hit.Kind == PlanePlaneIntersectionKind.Region && linePairs is { Count: > 0 }
                    ? PrepareCoincidentStraightRuns(a, b, planeA, planeB, linePairs, sections, cancellationToken)
                    : default;
                PrepareTrimBoundary(a, b, planeA, planeB, reverse: false, coveredEdges: certified.First);
                PrepareTrimBoundary(b, a, planeB, planeA, reverse: true, coveredEdges: certified.Second);
            }
            else if (hit.Segment is { } line)
            {
                var start = hit.Vertices[0];
                var end = hit.Vertices[1];
                PrepareSection(line, ParameterSegment(start.FirstParameters, end.FirstParameters),
                    ParameterSegment(start.SecondParameters, end.SecondParameters), coincident: false);
            }
        }
        else if (SurfaceIntersections.HaveIdenticalSplineCharts(a.Face.Surface, b.Face.Surface))
        {
            PrepareTrimBoundary(a, b, null, null, reverse: false);
            PrepareTrimBoundary(b, a, null, null, reverse: true);
        }
        else
        {
            if (HasExactAuthoredSpline(a.Face) && HasExactAuthoredSpline(b.Face) &&
                SurfaceIntersections.ReadBooleanAffineSplineTrimCharts(a.Face.Surface, b.Face.Surface, cancellationToken) is { } exactCharts &&
                TryPrepareExactSpline(exactCharts))
                return new(first, second, sections, points);

            var torus = planeB is not null
                ? SurfaceIntersections.IntersectLabeledTorusEquator(a.Face, a.Domain, planeB, b.Domain, tolerance, torusFirst: true)
                : planeA is not null
                    ? SurfaceIntersections.IntersectLabeledTorusEquator(b.Face, b.Domain, planeA, a.Domain, tolerance, torusFirst: false)
                    : null;
            if (torus is not null && TryPrepareTorus(torus))
                return new(first, second, sections, points);

            var analytic = planeB is not null ? ReadAnalyticSection(a, planeB, b.Domain, true)
                : planeA is not null ? ReadAnalyticSection(b, planeA, a.Domain, false)
                : Brep.TryIntersectScrewCylinderFaces(a.Face, b.Face, b.Domain, true, tolerance, cancellationToken)
                  ?? Brep.TryIntersectScrewCylinderFaces(b.Face, a.Face, a.Domain, false, tolerance, cancellationToken);
            SplineSurfaceIntersection hit;
            try
            {
                hit = analytic ?? SurfaceIntersections.IntersectSplineSupports(a.Face.Surface, a.Domain, b.Face.Surface, b.Domain,
                    tolerance, useTrimBoundaries: true,
                    preferRegularRuledSections: preferRegularRuledSections && a.Face.SurfaceLabel is CylinderFaceLabel,
                    cancellationToken: cancellationToken);
            }
            catch (ArithmeticException)
            {
                if (TryTraceBlendAgainstAnalyticSupport(a, b, tolerance, cancellationToken) is not { } traced)
                    throw;
                foreach (var section in traced.Curves.Span)
                    PrepareSection(section.Curve, section.FirstParameters, section.SecondParameters, coincident: false);
                foreach (var point in traced.Points.Span)
                    PreparePoint(point);
                foreach (var junction in traced.Junctions.Span)
                    PreparePoint(junction);
                return new(first, second, sections, points);
            }
            if (hit.TrimCharts is { } charts)
            {
                PrepareTrimBoundary(a, b, null, null, reverse: false, charts.FirstToSecond);
                PrepareTrimBoundary(b, a, null, null, reverse: true, charts.SecondToFirst);
            }
            else if (!hit.Overlaps.IsEmpty)
                throw new NotSupportedException("The coincident spline sections do not supply a supported trim correspondence.");
            foreach (var section in hit.Curves)
            {
                var conic = hit.ConicSupport is { } label ? ConicSectionForm.FromSpline(label, section.Curve) : null;
                PrepareSection(section.Curve, section.FirstParameters, section.SecondParameters,
                    section.Kind == SplineSectionKind.CoincidentBoundary, conic);
            }
            foreach (var point in hit.Points)
                PreparePoint(point);
            foreach (var junction in hit.Junctions)
                PreparePoint(junction);
        }

        return new(first, second, sections, points);

        static bool HasExactAuthoredSpline(BrepFace face) =>
            ReferenceEquals(face.Surface, face.NurbsForm) && face is
            {
                Plane: null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, ScrewSweepDefinition: null,
            };

        bool TryPrepareExactSpline(CoincidentSplineTrimCharts charts)
        {
            try
            {
                PrepareTrimBoundary(a, b, null, null, reverse: false, charts.FirstToSecond);
                PrepareTrimBoundary(b, a, null, null, reverse: true, charts.SecondToFirst);
                return true;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                // The support identity itself is exact, but a double-precision trim transfer
                // may be unrepresentable. Nothing is published yet; use the usual face search.
                sections.Clear();
                points.Clear();
                return false;
            }
        }

        bool TryPrepareTorus((SplineSurfaceIntersectionCurve Section, ConicSectionForm Conic)[] rings)
        {
            try
            {
                foreach (var (section, conic) in rings)
                    PrepareSection(section.Curve, section.FirstParameters, section.SecondParameters, coincident: false, conic);
                if (sections.All(section => section.Section.Pieces.Count > 0))
                    return true;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                // Nothing has been published to the proto graph. The spline path can still classify the pair.
            }
            sections.Clear();
            return false;
        }

        SplineSurfaceIntersection? ReadAnalyticSection(FacePairOperand curved, PlanarSurface3d plane, Bounds2d planeDomain, bool first) =>
            curved.Face.SurfaceLabel is CylinderFaceLabel
                ? SurfaceIntersections.IntersectLabeledCylinderPlane(curved.Face, curved.Domain, plane, planeDomain,
                    tolerance, cylinderFirst: first, cancellationToken)
                : SurfaceIntersections.IntersectLabeledSpherePlane(curved.Face, plane, planeDomain, tolerance, sphereFirst: first);

        void PrepareSection(ICurve3d curve, BSplineCurve uvA, BSplineCurve uvB, bool coincident, ConicSectionForm? conic = null)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = PrepareFaceIntersection(curve, a.Trace(uvA), b.Trace(uvB), tolerance, cancellationToken, conic,
                refineTangencies: !coincident);
            sections.Add((section, coincident));
        }

        void PreparePoint(SurfaceIntersectionSample sample)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var classA = a.Body.ClassifyFaceUv(a.Id, sample.FirstParameters, tolerance);
            var classB = b.Body.ClassifyFaceUv(b.Id, sample.SecondParameters, tolerance);
            if (classA.Location == BrepFacePointLocation.Outside || classB.Location == BrepFacePointLocation.Outside)
                return;
            points.Add(new(ReadPointContact(a, sample.FirstParameters, classA, sample.Point),
                ReadPointContact(b, sample.SecondParameters, classB, sample.Point)));
        }

        ProtoBoundaryContact ReadPointContact(FacePairOperand operand, Point2d uv, BrepFaceUvClassification location, Point3d guide)
        {
            var surface = operand.Face.Surface;
            var parameter = surface.ActiveSurfaceBounds.Clamp(uv);
            var lift = surface.Evaluate(parameter.X, parameter.Y);
            return ReadFaceContact(operand.Body, operand.Id, location, uv, lift, guide, tolerance);
        }

        void PrepareTrimBoundary(FacePairOperand source, FacePairOperand target, PlanarSurface3d? sourcePlane,
            PlanarSurface3d? targetPlane, bool reverse,
            Func<BSplineCurve, CancellationToken, CoincidentSplineTrimPair[]>? correspondence = null,
            HashSet<BrepEdgeId>? coveredEdges = null)
        {
            foreach (var loopId in source.Face.Loops)
            {
                var loop = source.Body.GetLoop(loopId);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trim = loop.GetTrim(i);
                    if (trim.Edge is { } covered && coveredEdges?.Contains(covered) == true)
                        continue;
                    var curve = trim.ParameterCurve;
                    var uv = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), tolerance);
                    if (useAuthoredEdgeTraversal && trim.Edge is { } edgeId)
                    {
                        var edge = source.Body.GetEdge(edgeId);
                        if (edge.RayTraversalIsReversed)
                            uv = uv.Reverse();
                        if (correspondence is null &&
                            (source.Body != target.Body || source.Id != target.Id) &&
                            edge.StartVertex is { } start && edge.EndVertex is { } end && start != end &&
                            edge.Curve is BSplineCurve spatial &&
                            !source.Body.IsFaceOnBothSidesOfEdge(source.Id, edgeId))
                        {
                            PrepareAuthoredBoundary(spatial, edge, uv);
                            continue;
                        }
                    }
                    PrepareTrim(uv, useAuthoredEdgeTraversal ? trim.Edge : null);
                }
            }
            if (source.Face.Loops.IsEmpty)
            {
                var bounds = source.Domain;
                Point2d[] corners = [bounds.Min, new(bounds.Max.X, bounds.Min.Y), bounds.Max, new(bounds.Min.X, bounds.Max.Y)];
                for (var i = 0; i < corners.Length; i++)
                    PrepareTrim(ParameterSegment(corners[i], corners[(i + 1) % corners.Length]));
            }

            void PrepareAuthoredBoundary(BSplineCurve spatial, BrepEdge edge, BSplineCurve uv)
            {
                // face_intersect_breps_cached trims the edge's spatial curve for coincident faces.
                var range = edge.Interval;
                var guide = spatial.Extract(range);
                if (edge.RayTraversalIsReversed)
                    guide = guide.Reverse();
                var own = range.HasSameBounds(uv.DomainStart, uv.DomainEnd) ? uv : uv.Reparameterize(range);
                var peer = own;
                if (targetPlane is not null)
                {
                    var projected = SurfaceParameterCurves.OnPlane(targetPlane, guide, range) as ICurve3d ??
                        throw new ArithmeticException("The spatial boundary could not be projected onto the other plane.");
                    peer = BrepCurveGeometry.ToBoundedSpline(projected, range, tolerance);
                }
                var zone = Math.Max(source.Face.Tolerance > 0 ? source.Face.Tolerance : source.Body.Tolerance,
                    target.Face.Tolerance > 0 ? target.Face.Tolerance : target.Body.Tolerance);
                var allowance = zone;
                var exactSupportScale = 0d;
                if (zone == 0 && (sourcePlane is not null && targetPlane is not null
                        ? LiesExactlyInPlane(guide, sourcePlane) && LiesExactlyInPlane(guide, targetPlane)
                        : source.Trace(own).Trace.TryExtractExactIsoparametricCurve(range, out var iso) &&
                          CurveGapQueries.TryBoundAlignedSplineControls(guide, iso, out var difference) && difference == 0))
                {
                    // The guide lies on both supports exactly. Its stored double UVs can still round on evaluation.
                    var sourceBounds = source.Face.Surface.GetControlNetBounds();
                    var peerBounds = target.Face.Surface.GetControlNetBounds();
                    var bounds = sourceBounds.Union(peerBounds);
                    exactSupportScale = Math.Max(bounds.Min.MaximumMagnitude, bounds.Max.MaximumMagnitude);
                    allowance = CertifiedGeometry.Gamma(256) * exactSupportScale;
                }
                var section = PrepareFaceIntersectionCore(guide, a.Trace(reverse ? peer : own), b.Trace(reverse ? own : peer),
                    zone, cancellationToken, conic: null, refineTangencies: false, allowance, allowance, exactSupportScale);
                // The other face's rectangle may clip the guide. Only the retained pieces have two modeled lifts.
                var resolution = Math.Max(double.Epsilon, allowance / 8);
                foreach (var piece in section.Pieces)
                {
                    if (!FitsLift(own, source.Face.Surface, sourcePlane, piece.Interval) ||
                        !FitsLift(peer, target.Face.Surface, targetPlane, piece.Interval))
                        throw new ArithmeticException("The spatial boundary could not be certified on both faces over its classified interval.");
                }
                sections.Add((section, true));

                bool FitsLift(BSplineCurve parameters, BSplineSurface support, PlanarSurface3d? plane, ParameterInterval retained)
                {
                    if (guide.TryBoundLiftGap(parameters, support, out var gap, retained, resolution, allowance, cancellationToken))
                        return gap <= allowance;
                    if (plane is null || retained == range)
                        return false;

                    // At a clip station such as 1/3, the restricted UV endpoint may round just outside
                    // the active rectangle. Certify a bounded witness on the same clock and charge its
                    // entire separation from the original UV curve to the model-space allowance.
                    var restricted = parameters.Extract(retained);
                    var domain = support.ActiveSurfaceBounds;
                    var controls = restricted.ControlPoints.ToArray();
                    for (var i = 0; i < controls.Length; i++)
                        controls[i] = new(domain.U.Clamp(controls[i].X), domain.V.Clamp(controls[i].Y), 0);
                    var witness = BSplineCurve.FromControlNet(restricted.Degree, controls, restricted.Knots, restricted.Weights);
                    if (!parameters.TryBoundCorrespondenceGap(retained, witness, retained, out var uvGap, cancellationToken: cancellationToken) ||
                        uvGap > CertifiedGeometry.Gamma(256) * domain.MaximumMagnitude ||
                        !guide.TryBoundLiftGap(witness, support, out gap, retained, resolution, allowance, cancellationToken))
                        return false;
                    var chartScale = new RoundedVector3d(plane.AxisU).ScaledLength() + new RoundedVector3d(plane.AxisV).ScaledLength();
                    return (gap + uvGap * chartScale).High <= allowance;
                }
            }

            static bool LiesExactlyInPlane(BSplineCurve guide, PlanarSurface3d plane)
            {
                if (!FloatingPointExpansion.TryDeterminant(plane.AxisU, plane.AxisV, plane.Origin.OffsetFrom(default), out var normalOrigin))
                    return false;
                foreach (var point in guide.ControlPoints)
                    if (!FloatingPointExpansion.TryDeterminant(plane.AxisU, plane.AxisV, point.OffsetFrom(default), out var normalPoint) ||
                        !FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(normalPoint, normalOrigin)))
                        return false;
                return true;
            }

            void PrepareTrim(BSplineCurve uv, BrepEdgeId? rawEdge = null)
            {
                if (correspondence is not null)
                {
                    foreach (var pair in correspondence(uv, cancellationToken))
                    {
                        if (rawEdge is { } id &&
                            TryPrepareAuthoredCylinderBoundary(source, target, id, pair, reverse, cancellationToken) is { } section)
                            sections.Add((section, true));
                        else
                            PrepareSection(source.Trace(pair.Source).Trace, reverse ? pair.Target : pair.Source,
                                reverse ? pair.Source : pair.Target, coincident: true);
                    }
                    return;
                }
                ICurve3d curve = source.Trace(uv).Trace;
                var targetUv = uv;
                if (sourcePlane is not null && targetPlane is not null)
                {
                    var controls = new Point3d[uv.ControlPoints.Length];
                    for (var j = 0; j < controls.Length; j++)
                        controls[j] = sourcePlane.Evaluate(uv.ControlPoints[j].X, uv.ControlPoints[j].Y);
                    curve = BSplineCurve.FromControlNet(uv.Degree, controls, uv.Knots, uv.Weights);
                    var range = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
                    var otherChart = SurfaceParameterCurves.OnPlane(targetPlane, curve, range) as ICurve3d ??
                        throw new ArithmeticException("A planar trim could not be expressed in the other face chart.");
                    targetUv = BrepCurveGeometry.ToBoundedSpline(otherChart, range, tolerance);
                }
                PrepareSection(curve, reverse ? targetUv : uv, reverse ? uv : targetUv, coincident: true);
            }
        }
    }

    private ProtoFaceIntersectionResult ApplyFacePair(PreparedFacePair prepared, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var edges = new List<ProtoEdgeId>();
        var seen = new HashSet<ProtoEdgeId>();
        var vertices = new List<ProtoVertexId>();
        var usedVertices = new HashSet<ProtoVertexId>();
        ProtoFaceId? relationship = null;
        foreach (var (section, coincident) in prepared.Sections)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var result = ApplyFaceIntersection(section, prepared.First, prepared.Second, tolerance, coincident, cancellationToken);
            relationship ??= result.CoincidentFace;
            foreach (var edge in result.Edges.Span)
            {
                if (!seen.Add(edge))
                    continue;
                edges.Add(edge);
                var model = GetEdge(edge);
                if (model.Start is { } start)
                    usedVertices.Add(start);
                if (model.End is { } end)
                    usedVertices.Add(end);
            }
            foreach (var vertex in result.IsolatedVertices.Span)
                vertices.Add(vertex);
        }
        foreach (var point in prepared.Points)
        {
            var position = point.First.Witness.Point.Midpoint(point.Second.Witness.Point);
            if (FindOrAddIntersectionVertex(position, tolerance, point.First, point.Second, cancellationToken: cancellationToken) is { } placed)
                vertices.Add(placed.Vertex);
        }
        return new(edges.ToArray(), vertices.Where(id => !usedVertices.Contains(id)).Distinct().ToArray(), relationship);
    }

    private sealed record PreparedFacePair((Brep Body, BrepFaceId Face) First, (Brep Body, BrepFaceId Face) Second,
        List<(PreparedFaceIntersection Section, bool Coincident)> Sections, List<ProtoEdgeSources> Points);

    private static FacePairOperand ReadOperand((Brep Body, BrepFaceId Face) reference)
    {
        if ((uint)reference.Face.Index >= reference.Body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(reference));
        var face = reference.Body.GetFace(reference.Face);
        return new(reference.Body, reference.Face, face, new FaceUvRegion(reference.Body, face).Domain);
    }

    private static BSplineCurve ParameterSegment(Point2d start, Point2d end) =>
        new(1, [new(start.X, start.Y, 0), new(end.X, end.Y, 0)], [0, 0, 1, 1]);

    private readonly record struct FacePairOperand(Brep Body, BrepFaceId Id, BrepFace Face, Bounds2d Domain)
    {
        internal ProtoFaceTrace Trace(BSplineCurve parameters) => new(Body, Id, new(Face.Surface, parameters));
    }
}
