// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the wall/cone successor in SolidCore #19967 after the first conical chamfer.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertWallConeChamfer(Brep body, BrepEdgeId guide, double width, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? chamfered)
    {
        chamfered = null;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length, body.Shells.Length) != (7, 15, 10, 7, 2) ||
            body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid || !(width > tolerance) ||
            body.GetRadialEdgeUses(guide) is not [var first, var second] || first.Face == second.Face ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        var original = body.GetEdge(guide);
        if (original is not { Curve: BSplineCurve { Degree: 2 } hyperbola, MassAttribute: null, StartVertex: { } start, EndVertex: { } end } ||
            start == end || body.GetEdgeConvexityAtVertex(guide, start, AngularRoundoff) is not true ||
            body.GetEdgeConvexityAtVertex(guide, end, AngularRoundoff) is false)
            return false;

        var wallUse = body.GetFace(first.Face).Plane is not null ? first : second;
        var coneUse = wallUse == first ? second : first;
        var wall = body.GetFace(wallUse.Face);
        var cone = body.GetFace(coneUse.Face);
        if (wall is not { Plane: { } wallPlane, ProceduralBlend: null } ||
            cone is not { SurfaceLabel: ConeFaceLabel coneLabel, ProceduralBlend: null } ||
            !TryReadOpenCap(body, wallUse.Face, coneUse.Face, guide, start, out var startCap) ||
            !TryReadOpenCap(body, wallUse.Face, coneUse.Face, guide, end, out var endCap) ||
            body.GetFace(startCap.Id) is not { Plane: { } floor, ProceduralBlend: null } ||
            body.GetFace(endCap.Id) is not { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralBlend: null } ||
            !cone.Surface.LiesOnAnalyticSupport(new ConeSurface3d(coneLabel.Frame, coneLabel.RadiusAtOrigin, coneLabel.HalfAngleRadians)) ||
            !body.GetFace(endCap.Id).Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return false;
        var axis = coneLabel.Frame.ZAxis;
        var startPoint = body.GetVertex(start).Point;
        var endPoint = body.GetVertex(end).Point;
        var lift = endPoint.OffsetFrom(startPoint).Dot(axis);
        var center = coneLabel.Frame.Origin;
        var scale = Math.Max(cylinder.Radius, Math.Max(center.MaximumMagnitude, endPoint.MaximumMagnitude));
        var contact = 8192 * (Math.BitIncrement(1) - 1) * Math.Max(1, scale);
        if (!(contact <= tolerance / 4 && width < lift / 3) ||
            Math.Abs(wallPlane.Normal.Dot(axis)) > AngularRoundoff ||
            floor.Normal.Cross(axis).Length > AngularRoundoff ||
            cylinder.Frame.ZAxis.Cross(axis).Length > AngularRoundoff ||
            cylinder.Frame.Origin.OffsetFrom(center).Cross(axis).Length > contact ||
            Math.Abs(coneLabel.HalfAngleRadians - Math.PI / 4) > AngularRoundoff ||
            !WallConeGuideHasIncreasingHeight(hyperbola, original.Interval, axis) ||
            !CheckWallConeEdgeTrims(body, guide, tolerance, token))
            return false;
        var held = new[] { startCap.First, startCap.Second, endCap.First, endCap.Second };
        if (held.Distinct().Count() != held.Length)
            return false;
        foreach (var id in held)
        {
            if (!CheckWallConeEdgeTrims(body, id, tolerance, token))
                return false;
        }

        if (!body.TryCreateChamferSurface(guide, wallUse.Face, ChamferSize.FromSetbacks(width, width),
                out var definition, tolerance / 10) ||
            !TryContinueWallConeSection(definition, tolerance, out var continued, out var form) ||
            !TryCutWallConeEnds(body, continued, form, floor, cylinder, startCap, endCap, start, end,
                tolerance, contact, token, out var near, out var far) ||
            !ReadWallConeRail(body, wallUse, form, near, far, 0, tolerance, contact, token, out var wallRail) ||
            !ReadWallConeRail(body, coneUse, form, near, far, 1, tolerance, contact, token, out var coneRail) ||
            !ClearsOpenRoundFaces(body, wallUse.Face, coneUse.Face, startCap.Id, endCap.Id, form.NurbsForm,
                tolerance + form.FormDeviationBound) ||
            !TryAssembleOpenRound(body, guide, start, end, wallRail, coneRail, near, far, form.NurbsForm, null,
                out var candidate, contactReach: contact, preserveLocalEndClocks: true))
            return false;

        // The existing closure copies the original edges and both trim clocks.
        // Verify the introduced rails and ribs after the shell directions have been assigned.
        foreach (var id in new[] { guide, new BrepEdgeId(body.Edges.Length), new(body.Edges.Length + 1), new(body.Edges.Length + 2) })
        {
            if (!CheckWallConeEdgeTrims(candidate, id, tolerance, token))
                return false;
        }
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;

        chamfered = candidate;
        return true;
    }

    private static bool WallConeGuideHasIncreasingHeight(BSplineCurve guide, ParameterInterval range, Vector3d axis)
    {
        // Positive rational weights and increasing axial control ordinates give
        // an everywhere regular directed guide. The vertical wall normal cannot
        // become parallel to the 45-degree cone normal, so convexity at the
        // beginning fixes the side of the material wedge across this guide.
        var spans = guide.GetBezierSpans(range);
        if (spans.Length is < 1 or > 16)
            return false;
        var axial = new RoundedVector3d(axis);
        foreach (var span in spans)
        {
            foreach (var weight in span.Weights)
                if (!(weight > 0))
                    return false;
            var controls = span.ControlPoints;
            for (var i = 1; i < controls.Length; i++)
                if (!((new RoundedVector3d(controls[i]) - new RoundedVector3d(controls[i - 1])).Dot(axial).Low > 0))
                    return false;
        }
        return true;
    }

    private static bool TryContinueWallConeSection(ChamferSurface3d source, double tolerance,
        [NotNullWhen(true)] out ChamferSurface3d? definition, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface)
    {
        definition = null;
        surface = null;
        if (source.Leader is not BSplineCurve leader ||
            source.FirstSeed is not BSplineCurve2d first || !first.EmbeddedCurve.TryToBSplineCurve(out var firstSpline) ||
            source.SecondSeed is not BSplineCurve2d second || !second.EmbeddedCurve.TryToBSplineCurve(out var secondSpline))
            return false;

        // Continue only the solver's temporary end spans. The source body and its
        // actual contact carriers keep their own domain and stored knot vectors.
        var u = source.Domain.U;
        var margin = .3 * u.Length;
        var active = new ParameterInterval(u.Min - margin, u.Max + margin);
        if (!(active.Min < u.Min && u.Max < active.Max))
            return false;
        var trimmed = new ChamferSurface3d(source.First, source.Second, Continue(leader),
            BSplineCurve2d.FromPolynomialFit(Continue(firstSpline)),
            BSplineCurve2d.FromPolynomialFit(Continue(secondSpline)), source.Sizes, active, source.Tolerance);
        if (!trimmed.TryCreateSplineForm(tolerance / 8, out surface) ||
            surface.NurbsForm is not { DegreeU: 3, DegreeV: 1, ControlPointCountV: 2 } net ||
            net.ControlPointCountU > 193 ||
            !net.Weights.IsEmpty && net.Weights.ContainsAnyExcept(1d))
            return false;
        definition = trimmed;
        return true;

        BSplineCurve Continue(BSplineCurve basis) => basis.Extract(u).ExtendToParameter(active.Min).ExtendToParameter(active.Max);
    }

    private static bool ReadWallConeRail(Brep body, BrepEdgeUseReference owner, ProceduralBlendSurface3d form, OpenRoundEnd near,
        OpenRoundEnd far, double side, double tolerance, double contact, CancellationToken token, [NotNullWhen(true)] out OpenRoundRail? rail)
    {
        rail = null;
        var first = side == 0 ? near.RoundTrim.DomainStart : near.RoundTrim.DomainEnd;
        var last = side == 0 ? far.RoundTrim.DomainStart : far.RoundTrim.DomainEnd;
        var nearU = near.RoundTrim.Evaluate(first).X;
        var farU = far.RoundTrim.Evaluate(last).X;
        if (!(nearU < farU))
            return false;
        var range = new ParameterInterval(nearU, farU);
        var face = body.GetFace(owner.Face);
        if (!TryReadWallConeFaceDomain(face, out var domain))
            return false;
        var curve = form.NurbsForm.CreateIsoCurveAtV(side, range);
        ICurve3d parameters;
        BSplineCurve trim;
        if (face.Plane is { } plane)
        {
            if (!TryProjectWallConePlaneRail(face, plane, curve, range, domain, tolerance, contact,
                    out var projected, out var planeTrim))
                return false;
            parameters = projected;
            trim = planeTrim;
        }
        else
        {
            if (!SurfaceParameterCurves.TryFit(face.Surface, new(curve, range), out var uv, tolerance / 16, domain) ||
                uv is not BSplineCurve2d fit || !fit.EmbeddedCurve.TryToBSplineCurve(out var fitted) ||
                !BoundWallConeLift(curve, fitted, face.Surface, domain, tolerance, token))
                return false;
            parameters = fitted;
            trim = fitted;
        }
        if (!FitsWallConeTrim(body, owner.Face, face, curve, trim, domain,
                side == 0 ? near.FirstEdge : near.SecondEdge, side == 0 ? far.FirstEdge : far.SecondEdge,
                tolerance, contact, token))
            return false;
        rail = new(owner.Face, face.Loops[owner.LoopIndex], (_, _) => parameters);
        return true;
    }

    private static bool TryProjectWallConePlaneRail(BrepFace face, PlanarSurface3d plane, BSplineCurve rail,
        ParameterInterval range, Bounds2d domain, double tolerance, double contact,
        [NotNullWhen(true)] out HomogeneousBSplineCurve2d? parameters, [NotNullWhen(true)] out BSplineCurve? trim)
    {
        parameters = null;
        trim = null;
        if (SurfaceParameterCurves.OnPlane(plane, rail, range) is not HomogeneousBSplineCurve2d projected)
            return false;
        var controls = projected.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            if (!(control.Weight > 0))
                return false;
            var point = new Point2d(control.Numerator.X / control.Weight, control.Numerator.Y / control.Weight);
            if (domain.Contains(point))
                continue;
            // Only a new endpoint can miss the original planar window by the
            // arithmetic difference between the certified net and the held foot.
            if (i != 0 && i != controls.Length - 1)
                return false;
            var held = new Point2d(domain.U.Clamp(point.X), domain.V.Clamp(point.Y));
            if (!CurveGapQueries.TryBoundPointDistance(plane.Evaluate(point.X, point.Y), plane.Evaluate(held.X, held.Y), out var gap) ||
                !(gap <= contact))
                return false;
            controls[i] = new(new Vector2d(held.X * control.Weight, held.Y * control.Weight), control.Weight);
        }
        var clipped = new HomogeneousBSplineCurve2d(projected.Degree, controls, projected.Knots);
        if (!Brep.TryBoundRoundUnderBoxCornerPlanarLift(face, rail, clipped, range, tolerance, out var upper) ||
            !(upper <= tolerance) || !clipped.EmbeddedCurve.TryToBSplineCurve(out trim))
            return false;
        parameters = clipped;
        return true;
    }

    private static bool CheckWallConeEdgeTrims(Brep body, BrepEdgeId id, double tolerance, CancellationToken token)
    {
        var edge = body.GetEdge(id);
        var window = edge.Interval;
        if (body.GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face)
            return false;
        return Check(first) && Check(second);

        bool Check(BrepEdgeUseReference use)
        {
            var face = body.GetFace(use.Face);
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != id || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } parameters ||
                !window.HasSameBounds(parameters.DomainStart, parameters.DomainEnd) ||
                !TryReadWallConeFaceDomain(face, out var domain))
                return false;
            while (parameters is BoundedUvCurve bounded)
                parameters = bounded.Source;
            token.ThrowIfCancellationRequested();
            if (body.TryBoundEdgeTrimGap(id, tolerance, out var paired, token) && paired <= tolerance)
                return true;
            return Brep.TryBoundRoundUnderBoxCornerPlanarLift(face, edge.Curve, parameters, window, tolerance, out var affine) &&
                affine <= tolerance || CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, parameters, face.Surface, domain, window,
                    tolerance, token, out var bound, allowPolynomialTaylor: true, usePolynomialPieces: true) && bound <= tolerance;
        }
    }

    private static bool TryReadWallConeFaceDomain(BrepFace face, out Bounds2d domain) =>
        face.Surface.ActiveSurfaceBounds.TryIntersect(face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds, out domain);

    private static bool BoundWallConeLift(BSplineCurve curve, BSplineCurve parameters, BSplineSurface support,
        Bounds2d domain, double tolerance, CancellationToken token)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        return CurveGapQueries.TryBoundLiftGapInDomain(curve, parameters, support, domain, range, tolerance, token,
            out var upper, allowPolynomialTaylor: true, usePolynomialPieces: true) && upper <= tolerance;
    }

    private static bool FitsWallConeTrim(Brep body, BrepFaceId id, BrepFace face, BSplineCurve spatial, BSplineCurve parameters,
        Bounds2d domain, BrepEdgeId first, BrepEdgeId last, double tolerance, double contact, CancellationToken token)
    {
        foreach (var point in parameters.ControlPoints)
            if (!domain.Contains(new Point2d(point.X, point.Y)))
                return false;
        var classified = body.ClassifyFaceCurve(id, new CurveOnSurface(face.Surface, parameters, domain), tolerance, token);
        var foundInterior = false;
        foreach (var piece in classified.Intervals)
        {
            var site = piece.Midpoint.Classification;
            if (site.Location == BrepFacePointLocation.Interior)
            {
                foundInterior = true;
                continue;
            }
            if (!IsExpectedEndContact(site, piece.Parameters))
                return false;
        }
        foreach (var hit in classified.IsolatedContacts)
            if (!IsExpectedEndContact(hit.Classification, new(hit.Parameter)))
                return false;
        return foundInterior;

        bool IsExpectedEndContact(BrepFaceUvClassification site, ParameterInterval range)
        {
            // A fitted trace can be classified as the original trim for a few
            // subdivisions at the contact. Authorize only that end's actual
            // edge and only within the arithmetic enclosure of its held point.
            if (site.Location != BrepFacePointLocation.Edge || site.Edge is not { } edge || edge != first && edge != last)
                return false;
            var begin = edge == first;
            var end = begin ? spatial.DomainStart : spatial.DomainEnd;
            var endpoint = spatial.Evaluate(end, begin ? SplineKnotSide.Right : SplineKnotSide.Left);
            if (range.Length == 0)
                return CurveGapQueries.TryBoundPointDistance(spatial.Evaluate(range.Min), endpoint, out var pointGap) && pointGap <= contact;
            var piece = spatial.Extract(range);
            foreach (var point in piece.ControlPoints)
                if (!CurveGapQueries.TryBoundPointDistance(point, endpoint, out var controlGap) || !(controlGap <= contact))
                    return false;
            return true;
        }
    }
}
