// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the conic round and its two true end-face sections for SolidCore #21938.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private const int MaximumFlatShaftSectionControls = 769;

    internal sealed record OpenShaftFlatEndSection(BrepVertexId OriginalCorner, BrepEdgeId Rim,
        ParameterInterval RimRemainder, ParameterInterval ChordRemainder, SetbackTrimTrace Trace,
        double RoundLiftBound, double BottomLiftBound);

    internal sealed record OpenShaftFlatEndGeometry(BrepFaceId Cylinder, BrepFaceId Wall, BrepFaceId Bottom,
        BrepFaceId Top, BrepEdgeId Chord, BrepEdgeId Seam, BrepEdgeId[] Guides, RationalRoundPatch Round,
        OpenShaftFlatEndSection First, OpenShaftFlatEndSection Last);

    internal static bool TryPrepareOpenShaftFlatEndGeometry(Brep body, BrepEdgeId selected, double radius,
        double tolerance, [NotNullWhen(true)] out OpenShaftFlatEndGeometry? result, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(radius > tolerance && tolerance > 0 && double.IsFinite(radius) && double.IsFinite(tolerance)) ||
            (uint)selected.Index >= body.Edges.Length)
            return false;
        try
        {
            return TryPrepareFlatShaftSections(body, selected, radius, tolerance, cancellationToken, out result);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryPrepareFlatShaftSections(Brep body, BrepEdgeId selected, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out OpenShaftFlatEndGeometry? result)
    {
        result = null;
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length, body.Shells.Length) != (4, 6, 4, 4, 2) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            body.GetRadialEdgeUses(selected) is not [var a, var b] || a.Face == b.Face ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;

        var cylinderUse = body.GetFace(a.Face).SurfaceLabel is CylinderFaceLabel ? a : b;
        var wallUse = cylinderUse == a ? b : a;
        var cylinder = body.GetFace(cylinderUse.Face);
        var wall = body.GetFace(wallUse.Face);
        if (cylinder.SurfaceLabel is not CylinderFaceLabel label || !IsOriginalShaftFace(cylinder) ||
            !IsOriginalShaftFace(wall) || wall.SurfaceLabel is not null ||
            !cylinder.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
            !AffineSurfaceChart.TryCreate(wall.Surface, out var wallChart) ||
            !(label.Radius - radius > tolerance))
            return false;

        var cylinderEdges = body.GetLoop(cylinder.Loops[0]).Edges.ToArray();
        var wallEdges = body.GetLoop(wall.Loops[0]).Edges.ToArray();
        var guides = wallEdges.Select(use => use.Edge).Intersect(cylinderEdges.Select(use => use.Edge)).ToArray();
        if (guides.Length is < 1 or > 2 || !guides.Contains(selected) || cylinderEdges.Length != 6 ||
            !TryReadFlatShaftEnds(body, cylinderUse.Face, wallUse.Face, guides,
                out var firstCorner, out var lastCorner, out var firstSite, out var lastSite) ||
            firstSite.Id != lastSite.Id || firstSite.Second != lastSite.Second ||
            wallEdges.Length != guides.Length + 1)
            return false;
        var bottomId = firstSite.Id;
        var topId = Enumerable.Range(0, 4).Select(i => new BrepFaceId(i))
            .Single(id => id != cylinderUse.Face && id != wallUse.Face && id != bottomId);
        var bottom = body.GetFace(bottomId);
        var top = body.GetFace(topId);
        if (!IsOriginalShaftFace(bottom) || !IsOriginalShaftFace(top) ||
            !AffineSurfaceChart.TryCreate(bottom.Surface, out var bottomChart) ||
            !AffineSurfaceChart.TryCreate(top.Surface, out var topChart) ||
            body.GetLoop(top.Loops[0]).Edges is not [var topUse] ||
            body.GetEdge(topUse.Edge) is not { StartVertex: { } topVertex, EndVertex: { } closedEnd } || topVertex != closedEnd ||
            body.GetEdge(firstSite.Second) is not { Curve: LineSegment3d, MassAttribute: null } ||
            !HasCertifiedTwoOwnerTrims(body, firstSite.Second, tolerance, requireSameClock: true, token) ||
            !body.TryBoundEdgeTrimGap(firstSite.Second, tolerance, out var chordGap, token) || !(chordGap <= tolerance))
            return false;

        var axis = label.Frame.ZAxis;
        var normal = wallChart.Frame.ZAxis;
        if (normal.Dot(axis) > 0)
            normal = normal.Scale(-1);
        var slope = -normal.Dot(axis);
        var radialNormal = normal.Add(axis.Scale(slope));
        if (!radialNormal.TryGetLengthAndDirection(out var cosine, out var forward) ||
            !(slope > 0 && slope < .25 && cosine > .95) ||
            bottomChart.Frame.ZAxis.Cross(axis).Length > AngularRoundoff ||
            topChart.Frame.ZAxis.Cross(axis).Length > AngularRoundoff)
            return false;
        var across = axis.Cross(forward);
        var root = label.Frame.Origin.Along(axis, bottomChart.Frame.Origin.OffsetFrom(label.Frame.Origin).Dot(axis));
        var depth = wallChart.Frame.Origin.OffsetFrom(root).Dot(normal) / cosine;
        var height = topChart.Frame.Origin.OffsetFrom(root).Dot(axis);
        var scale = Math.Max(label.Radius, Math.Max(root.MaximumMagnitude, topChart.Frame.Origin.MaximumMagnitude));
        var arithmetic = CertifiedGeometry.Gamma(512) * Math.Max(1, scale);
        if (!(arithmetic <= tolerance / 64 && depth > tolerance && depth < label.Radius - tolerance && height > radius) ||
            !TryReadFlatShaftSeam(body, cylinderUse.Face, cylinderEdges, topVertex, axis, arithmetic, tolerance, token, out var seam))
            return false;

        var bottomEdges = body.GetLoop(bottom.Loops[0]).Edges;
        if (bottomEdges.Length != (firstSite.First == lastSite.First ? 2 : 3) ||
            !ReadsFlatShaftRim(body, firstSite.First, cylinderUse.Face, bottomId, tolerance, arithmetic, token) ||
            firstSite.First != lastSite.First &&
            !ReadsFlatShaftRim(body, lastSite.First, cylinderUse.Face, bottomId, tolerance, arithmetic, token))
            return false;
        var firstPoint = body.GetVertex(firstCorner).Point;
        var lastPoint = body.GetVertex(lastCorner).Point;
        if (firstPoint.OffsetFrom(root).Dot(across) > lastPoint.OffsetFrom(root).Dot(across))
            (firstPoint, lastPoint, firstCorner, lastCorner, firstSite, lastSite) =
                (lastPoint, firstPoint, lastCorner, firstCorner, lastSite, firstSite);
        var halfChord = CircularLineIntersection.HalfChordLength(label.Radius, depth);
        if (!Near(firstPoint, root.Along(forward, depth).Along(across, -halfChord), arithmetic) ||
            !Near(lastPoint, root.Along(forward, depth).Along(across, halfChord), arithmetic))
            return false;

        foreach (var id in guides)
        {
            token.ThrowIfCancellationRequested();
            if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token) ||
                !body.TryBoundEdgeTrimGap(id, tolerance, out var paired, token) || !(paired <= tolerance))
                return false;
        }

        // On the inset cylinder, the center's height is (cosine * (x - depth) + radius) / slope.
        // Its wall and cylinder contacts cross the original bottom at different x values.
        var inner = label.Radius - radius;
        var cylinderFoot = depth - radius / cosine;
        var wallFoot = depth - radius * cosine;
        if (!(cylinderFoot > -inner + arithmetic && wallFoot < inner - arithmetic))
            return false;
        // Within 45 degrees of the rear radial direction, the contact approaches the
        // limiting tangent. Certify two transverse halves separately in this sector.
        var splitSection = ((RoundedInterval)cylinderFoot).TightMultiply(Math.Sqrt(2)).High < -inner;
        var beforeContact = double.Lerp(cylinderFoot, -inner, 1d / 16);
        var turn = Math.Acos(beforeContact / inner);
        if (!body.TryTraceRollingBallSpine(selected, radius, out var trace, tolerance / 16) ||
            !trace.TryEvaluate(new ParameterInterval(trace.DomainStart, trace.DomainEnd).Midpoint, out var witness))
            return false;
        var offsets = trace.SignedOffsets;
        var cylinderFirst = cylinderUse == a;
        if (body.ReadExactSpineContact(cylinderUse, cylinderFirst ? offsets.First : offsets.Second) is not { } first ||
            body.ReadExactSpineContact(wallUse, cylinderFirst ? offsets.Second : offsets.First) is not { } second ||
            !TryBuildExactRationalRound(first, second, At(-turn), witness, At(turn), closed: false, radius, tolerance,
                allowNodal: false, out var round) || round.Definition.Class != ExactRoundClass.Conic)
            return false;

        var chart = round.Surface.ActiveSurfaceBounds;
        // The only foreign face is the untouched top. The whole positive-weight net stays below it.
        foreach (var point in round.Surface.ControlPoints)
            if (!((new RoundedVector3d(point) - new RoundedVector3d(root)).Dot(new(axis)).High < height - tolerance))
                return false;
        var floor = new PlanarSurface3d(bottomChart.Frame.Origin, bottomChart.Frame.XAxis, bottomChart.Frame.YAxis);
        var floorBounds = new Bounds2d(bottomChart.U, bottomChart.V);
        if (!TryReadFlatShaftBottomSection(round.Surface, floor, floorBounds, new(chart.U.Min, chart.U.Midpoint), splitSection,
                tolerance, arithmetic, token, out var near) ||
            !TryReadFlatShaftBottomSection(round.Surface, floor, floorBounds, new(chart.U.Midpoint, chart.U.Max), splitSection,
                tolerance, arithmetic, token, out var far) ||
            !TryProveFlatShaftSection(body, bottom, bottomChart, round.Surface, firstSite, firstCorner, near, tolerance,
                arithmetic, token, out var firstSection) ||
            !TryProveFlatShaftSection(body, bottom, bottomChart, round.Surface, lastSite, lastCorner, far, tolerance,
                arithmetic, token, out var lastSection) ||
            !FirstBeforeLast(firstSection.Trace.FirstTrim, lastSection.Trace.FirstTrim) ||
            !FlatShaftRetainedMiddle(body.GetEdge(firstSite.Second).Interval, firstSection.ChordRemainder, lastSection.ChordRemainder) ||
            firstSite.First == lastSite.First &&
            !FlatShaftRetainedMiddle(body.GetEdge(firstSite.First).Interval, firstSection.RimRemainder, lastSection.RimRemainder))
            return false;

        result = new(cylinderUse.Face, wallUse.Face, bottomId, topId, firstSite.Second, seam, guides, round, firstSection, lastSection);
        return true;

        RollingBallSpineSample At(double angle)
        {
            var (sin, cos) = Math.SinCos(angle);
            var x = inner * cos;
            var y = inner * sin;
            var center = root.Along(forward, x).Along(across, y).Along(axis, (cosine * (x - depth) + radius) / slope);
            var derivative = forward.Scale(-y).Add(across.Scale(x)).Add(axis.Scale(-y * cosine / slope));
            return new(center, derivative, default, default, default, default);
        }

        static bool FirstBeforeLast(BSplineCurve2d near, BSplineCurve2d far) =>
            near.ControlPoints.ToArray().Max(point => point.X) < far.ControlPoints.ToArray().Min(point => point.X);
    }

    private static bool TryReadFlatShaftBottomSection(BSplineSurface round, PlanarSurface3d floor, Bounds2d floorBounds,
        ParameterInterval side, bool split, double tolerance, double arithmetic, CancellationToken token,
        [NotNullWhen(true)] out SetbackTrimTrace? fit)
    {
        fit = null;
        if (!split)
            return TryRead(round, out fit);

        var chart = round.ActiveSurfaceBounds;
        var middle = chart.V.Midpoint;
        if (!(chart.V.Min < middle && middle < chart.V.Max) ||
            !TryRead(round.Extract(new Bounds2d(chart.U, new ParameterInterval(chart.V.Min, middle))), out var first) ||
            !TryRead(round.Extract(new Bounds2d(chart.U, new ParameterInterval(middle, chart.V.Max))), out var last))
            return false;

        // Both transverse solves identify one root on the same parent isocurve.
        // Their common station must coincide before a single cubic trim can retain it.
        if (first.FirstTrim.ControlPoints[^1].Y != middle || last.FirstTrim.ControlPoints[0].Y != middle ||
            !CurveGapQueries.TryBoundPointDistance(first.Curve.ControlPoints[^1], last.Curve.ControlPoints[0], out var gap) ||
            !(gap <= arithmetic) ||
            !TryJoinParameters(first.FirstTrim, last.FirstTrim, out var onRound) ||
            !TryJoinParameters(first.SecondTrim, last.SecondTrim, out var onFloor))
            return false;
        fit = new(Join(first.Curve, last.Curve), onRound, onFloor);
        return true;

        bool TryRead(BSplineSurface surface, [NotNullWhen(true)] out SetbackTrimTrace? result)
        {
            token.ThrowIfCancellationRequested();
            if (TryTrimNodalRoundEnd(surface, floor, floorBounds, side, tolerance, out result) &&
                result.Curve is { Degree: 3, IsClamped: true, Weights.IsEmpty: true } &&
                result.Curve.ControlPoints.Length <= MaximumFlatShaftSectionControls)
                return true;
            result = null;
            return false;
        }

        bool TryJoinParameters(BSplineCurve2d a, BSplineCurve2d b, [NotNullWhen(true)] out BSplineCurve2d? result)
        {
            result = null;
            if (!a.EmbeddedCurve.TryToBSplineCurve(out var left) || !b.EmbeddedCurve.TryToBSplineCurve(out var right) ||
                !CurveGapQueries.TryBoundPointDistance(left.ControlPoints[^1], right.ControlPoints[0], out var uvGap) ||
                !(uvGap <= arithmetic))
                return false;
            result = BSplineCurve2d.FromPolynomialFit(Join(left, right));
            return true;
        }

        static BSplineCurve Join(BSplineCurve a, BSplineCurve b) =>
            BSplineCurve.JoinExtension(a.Reparameterize(new(0, .5)), b.Reparameterize(new(.5, 1)));
    }

    private static bool IsOriginalShaftFace(BrepFace face) =>
        face is { Loops.Length: 1, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, OffsetDefinition: null,
            NativeScrewProvenance: null, ScrewSweepDefinition: null, MassAttribute: null };

    private static bool TryReadFlatShaftEnds(Brep body, BrepFaceId cylinder, BrepFaceId wall, BrepEdgeId[] guides,
        out BrepVertexId first, out BrepVertexId last, [NotNullWhen(true)] out OpenCapSite? near, [NotNullWhen(true)] out OpenCapSite? far)
    {
        first = last = default;
        near = far = null;
        var ends = new List<(BrepEdgeId Edge, BrepVertexId Vertex)>(4);
        foreach (var guide in guides)
        {
            if (body.GetEdge(guide) is not { Curve: BSplineCurve { Degree: 2 }, MassAttribute: null,
                    StartVertex: { } start, EndVertex: { } end } || start == end)
                return false;
            ends.Add((guide, start));
            ends.Add((guide, end));
        }
        var terminals = ends.GroupBy(end => end.Vertex).Where(group => group.Count() == 1).Select(group => group.Single()).ToArray();
        if (terminals is not [var a, var b] ||
            !TryReadOpenCap(body, cylinder, wall, a.Edge, a.Vertex, out near) ||
            !TryReadOpenCap(body, cylinder, wall, b.Edge, b.Vertex, out far))
            return false;
        (first, last) = (a.Vertex, b.Vertex);
        return true;
    }

    private static bool TryReadFlatShaftSeam(Brep body, BrepFaceId wall, BrepEdgeUse[] edges, BrepVertexId top, Vector3d axis,
        double arithmetic, double tolerance, CancellationToken token, out BrepEdgeId seam)
    {
        seam = default;
        var repeated = edges.GroupBy(use => use.Edge).Where(group => group.Count() > 1).ToArray();
        if (repeated is not [var pair] || pair.Count() != 2 ||
            body.GetRadialEdgeUses(pair.Key) is not [var a, var b] || a.Face != wall || b.Face != wall || a.IsUpper == b.IsUpper ||
            body.GetEdge(pair.Key) is not { Curve: LineSegment3d line, MassAttribute: null } edge ||
            edge.StartVertex != top && edge.EndVertex != top || line.End.OffsetFrom(line.Start).Cross(axis).Length > arithmetic ||
            !body.TryBoundEdgeTrimGap(pair.Key, tolerance, out var lift, token) || !(lift <= tolerance))
            return false;
        var domain = body.GetFace(wall).Surface.ActiveSurfaceBounds;
        var lower = false;
        var upper = false;
        foreach (var use in pair)
        {
            if (use.ParameterCurve is not LineSegment3d && use.ParameterCurve is not BoundedUvCurve { Source: LineSegment3d } ||
                !edge.Interval.HasSameBounds(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd))
                return false;
            var uv = use.ParameterCurve;
            var at = uv.Evaluate(edge.Interval.Min);
            if (uv.Evaluate(edge.Interval.Max, SplineKnotSide.Left).X != at.X)
                return false;
            lower |= at.X == domain.U.Min;
            upper |= at.X == domain.U.Max;
        }
        seam = pair.Key;
        return lower && upper;
    }

    private static bool ReadsFlatShaftRim(Brep body, BrepEdgeId rim, BrepFaceId wall, BrepFaceId floor,
        double tolerance, double arithmetic, CancellationToken token)
    {
        var edge = body.GetEdge(rim);
        if (edge is not { Curve: BSplineCurve { Degree: 2 }, MassAttribute: null } ||
            body.GetRadialEdgeUses(rim) is not [var a, var b] ||
            (a.Face, b.Face) != (floor, wall) && (a.Face, b.Face) != (wall, floor))
            return false;
        foreach (var use in body.GetRadialEdgeUses(rim))
        {
            token.ThrowIfCancellationRequested();
            var face = body.GetFace(use.Face);
            var actual = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (actual.Edge != rim || actual.IsReversed != use.IsUpper || actual.ParameterCurve is not { } uv ||
                !edge.Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd))
                return false;
            while (uv is BoundedUvCurve bounded)
                uv = bounded.Source;
            if (use.Face == floor)
            {
                if (!ProveFlatShaftAffineRim(face, edge, uv, tolerance, arithmetic))
                    return false;
            }
            else if (!CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, uv, face.Surface,
                    face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds, edge.Interval, tolerance, token, out var lift,
                    allowPolynomialTaylor: true, usePolynomialPieces: true) || !(lift <= tolerance))
                return false;
        }
        return true;
    }

    private static bool ProveFlatShaftAffineRim(BrepFace face, BrepEdge edge, ICurve3d uv, double tolerance, double arithmetic)
    {
        // The original planar owner carries the same rational arc in its own affine chart.
        // Some controls sit a rounding step outside that chart, so debit potential chart clamping.
        if (SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0) is not { } plane ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial ||
            BrepCurveGeometry.ReadExactAffineSpline(uv, edge.Interval) is not { } trim ||
            spatial.Weights.IsEmpty || !spatial.Weights.SequenceEqual(trim.Weights) || spatial.Degree != trim.Degree ||
            !spatial.Knots.SequenceEqual(trim.Knots))
            return false;
        var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
        var origin = new RoundedVector3d(plane.Origin);
        var along = new RoundedVector3d(plane.AxisU);
        var across = new RoundedVector3d(plane.AxisV);
        var alongScale = along.ScaledLength();
        var acrossScale = across.ScaledLength();
        var debit = Brep.BoundEdgeTrimPlaneForm(plane, face.Surface);
        for (var i = 0; i < spatial.ControlPoints.Length; i++)
        {
            var point = trim.ControlPoints[i];
            if (!(spatial.Weights[i] > 0) || point.Z != 0)
                return false;
            var reference = origin + along * point.X + across * point.Y;
            var error = (new RoundedVector3d(spatial.ControlPoints[i]) - reference).ScaledLength();
            var uExcess = ((RoundedInterval)point.X).TightSubtract(domain.U.Clamp(point.X)).Magnitude;
            var vExcess = ((RoundedInterval)point.Y).TightSubtract(domain.V.Clamp(point.Y)).Magnitude;
            var clamp = alongScale.TightMultiply(uExcess).TightAdd(acrossScale.TightMultiply(vExcess));
            if (!(clamp.High <= arithmetic && error.TightAdd(clamp).TightAdd(debit).High <= tolerance))
                return false;
        }
        return true;
    }

    private static bool TryProveFlatShaftSection(Brep body, BrepFace floor, AffineSurfaceChart chart, BSplineSurface round,
        OpenCapSite site, BrepVertexId corner, SetbackTrimTrace fit, double tolerance, double arithmetic, CancellationToken token,
        [NotNullWhen(true)] out OpenShaftFlatEndSection? section)
    {
        section = null;
        token.ThrowIfCancellationRequested();
        var rib = fit.Curve;
        if (!TryClipFlatShaftHeldEdge(body.GetEdge(site.First), corner, rib.ControlPoints[0], arithmetic, out var rim) ||
            !TryClipFlatShaftHeldEdge(body.GetEdge(site.Second), corner, rib.ControlPoints[^1], arithmetic, out var chord) ||
            !TryProjectStraightCliffTrim(rib, chart, arithmetic, out var projected) ||
            projected is not BSplineCurve2d onBottom || !onBottom.EmbeddedCurve.TryToBSplineCurve(out var trim) ||
            !fit.FirstTrim.EmbeddedCurve.TryToBSplineCurve(out var onRound))
            return false;
        var window = new ParameterInterval(rib.DomainStart, rib.DomainEnd);
        var bottomDomain = new Bounds2d(chart.U, chart.V);
        if (!CurveGapQueries.TryBoundLiftGapInDomain(rib, onRound, round, round.ActiveSurfaceBounds, window,
                tolerance, token, out var roundGap, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(roundGap <= tolerance) ||
            !CurveGapQueries.TryBoundLiftGapInDomain(rib, trim, floor.Surface, bottomDomain, window,
                tolerance, token, out var floorGap, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(floorGap <= tolerance))
            return false;

        var classification = body.ClassifyFaceCurve(site.Id, new CurveOnSurface(floor.Surface, trim, bottomDomain), tolerance, token);
        var hasInterior = false;
        // A fitted tangent contact can classify as an edge over a tiny connected range.
        // Only its own held rim or chord can own that range, and only at that end of the section.
        var tangentReach = Math.Sqrt(tolerance * rib.ControlPoints[^1].OffsetFrom(rib.ControlPoints[0]).Length);
        foreach (var part in classification.Intervals)
        {
            var location = part.Midpoint.Classification;
            if (location.Location == BrepFacePointLocation.Interior)
                hasInterior = true;
            else if (!IsLocalEnd(location, part.Parameters))
                return false;
        }
        foreach (var contact in classification.IsolatedContacts)
            if (!IsLocalEnd(contact.Classification, new(contact.Parameter)))
                return false;
        if (!hasInterior)
            return false;
        section = new(corner, site.First, rim, chord, fit with { SecondTrim = onBottom }, roundGap, floorGap);
        return true;

        bool IsLocalEnd(BrepFaceUvClassification location, ParameterInterval part)
        {
            if (location.Location != BrepFacePointLocation.Edge || location.Edge is not { } owner)
                return false;
            var atStart = owner == site.First;
            if (atStart ? part.Min != window.Min : owner != site.Second || part.Max != window.Max)
                return false;
            var endpoint = atStart ? rib.ControlPoints[0] : rib.ControlPoints[^1];
            if (part.Length == 0)
                return Near(rib.Evaluate(part.Min), endpoint, tangentReach);
            foreach (var control in rib.Extract(part).ControlPoints)
                if (!Near(control, endpoint, tangentReach))
                    return false;
            return true;
        }
    }

    private static bool TryClipFlatShaftHeldEdge(BrepEdge edge, BrepVertexId corner, Point3d contact, double arithmetic,
        out ParameterInterval kept)
    {
        kept = default;
        var atStart = edge.StartVertex == corner;
        if (!atStart && edge.EndVertex != corner ||
            edge.Curve.SolvePoint(contact, new(CurvePointQuery.Intersect, arithmetic / 8), edge.Interval) is not [var hit] ||
            hit.IsRange || !(edge.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < edge.Interval.Max) ||
            !CurveGapQueries.TryBoundPointDistance(hit.Point, contact, out var gap) || !(gap <= arithmetic / 8))
            return false;
        kept = atStart ? new(hit.Parameters.Min, edge.Interval.Max) : new(edge.Interval.Min, hit.Parameters.Min);
        return true;
    }

    private static bool FlatShaftRetainedMiddle(ParameterInterval original, ParameterInterval near, ParameterInterval far)
    {
        var low = Math.Max(near.Min, far.Min);
        var high = Math.Min(near.Max, far.Max);
        return original.Min < low && low < high && high < original.Max;
    }
}
