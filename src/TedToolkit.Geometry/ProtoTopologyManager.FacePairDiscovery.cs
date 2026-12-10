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
                    preferRegularRuledSections: preferRegularRuledSections && a.Face.SurfaceLabel is CylinderFaceLabel);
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
                    if (useAuthoredEdgeTraversal && trim.Edge is { } edge && source.Body.GetEdge(edge).RayTraversalIsReversed)
                        uv = uv.Reverse();
                    PrepareTrim(uv);
                }
            }
            if (source.Face.Loops.IsEmpty)
            {
                var bounds = source.Domain;
                Point2d[] corners = [bounds.Min, new(bounds.Max.X, bounds.Min.Y), bounds.Max, new(bounds.Min.X, bounds.Max.Y)];
                for (var i = 0; i < corners.Length; i++)
                    PrepareTrim(ParameterSegment(corners[i], corners[(i + 1) % corners.Length]));
            }

            void PrepareTrim(BSplineCurve uv)
            {
                if (correspondence is not null)
                {
                    foreach (var (own, mapped) in correspondence(uv, cancellationToken))
                        PrepareSection(source.Trace(own).Trace, reverse ? mapped : own, reverse ? own : mapped, coincident: true);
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
