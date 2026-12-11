// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the first conical chamfer in solidcore-ops/tests/blend.rs (#19967).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record ConvexCircularRimEnd(OpenCapSite Site, PlanarSurface3d Plane, Bounds2d Window,
        BrepVertexId Vertex, Point3d Low, Point3d High);

    private static bool TryInsertConvexCircularRimChamfer(Brep body, BrepEdgeId guide, double width, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length, body.Shells.Length) != (6, 12, 8, 6, 2) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            body.GetRadialEdgeUses(guide) is not [var first, var second] || first.Face == second.Face)
            return false;
        var edge = body.GetEdge(guide);
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end || edge.MassAttribute is not null ||
            !TryReadOpenCircle(edge, tolerance / 8, out var circle, out var sweep) || !(sweep < Math.PI / 2) ||
            body.GetEdgeConvexityAtVertex(guide, start, 1e-8) is not true ||
            body.GetEdgeConvexityAtVertex(guide, end, 1e-8) is not true)
            return false;
        var wallUse = body.GetFace(first.Face).SurfaceLabel is CylinderFaceLabel ? first : second;
        var floorId = wallUse == first ? second.Face : first.Face;
        var wall = body.GetFace(wallUse.Face);
        if (wall.SurfaceLabel is not CylinderFaceLabel cylinder || wall.ProceduralBlend is not null ||
            !(cylinder.Radius > width + tolerance) || Math.Abs(cylinder.Radius - circle.Radius) > tolerance / 8 ||
            !wall.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
            body.GetFace(floorId).Plane is null || body.Faces.ToArray().Count(face => face.Plane is not null) != 5)
            return false;
        var axis = cylinder.Frame.ZAxis;
        var floorPosition = cylinder.Frame.ToLocal(circle.Center);
        if (double.Hypot(floorPosition.X, floorPosition.Y) > tolerance / 8 ||
            axis.Dot(circle.Frame.ZAxis) < 1 - AngularRoundoff || axis.Cross(circle.Frame.ZAxis).Length > AngularRoundoff)
            return false;
        var shell = body.Shells[body.GetRegion(body.Shells[0].Region).IsVoid ? 1 : 0];
        if (!shell.WireEdges.IsEmpty || shell.Faces.Length != body.Faces.Length)
            return false;
        var floorUse = shell.Faces.ToArray().Single(use => use.Face == floorId);
        if (!TryReadPlanarRoundFace(body, floorUse, tolerance, out var floor) ||
            floor.Inward.Dot(axis) < 1 - AngularRoundoff || floor.Inward.Cross(axis).Length > AngularRoundoff ||
            Math.Abs(floor.Chart.Frame.ToLocal(circle.Center).Z) > tolerance / 8)
            return false;

        var center = cylinder.Frame.Origin.Along(axis, floorPosition.Z);
        var radius = cylinder.Radius - width;
        var profileFrame = cylinder.Frame.Translate(center.OffsetFrom(cylinder.Frame.Origin));
        var cone = new ConeSurface3d(profileFrame, radius, Math.PI / 4);
        if (!ReadEnd(start, out var a) || !ReadEnd(end, out var b) || a.Site.Id == b.Site.Id ||
            a.Plane.Normal.Cross(b.Plane.Normal).Length > AngularRoundoff)
            return false;
        var originAngle = Angle(a.High);
        var through = ParameterInterval.Empty;
        foreach (var point in new[] { a.Low, a.High, b.Low, b.High })
            through = through.Include(originAngle + Math.IEEERemainder(Angle(point) - originAngle, Math.Tau));
        if (!(through.Length > 0 && through.Length < Math.PI / 2))
            return false;
        var modelRoundoff = 4096 * (Math.BitIncrement(1d) - 1) * Math.Max(center.MaximumMagnitude, cylinder.Radius);
        if (!(modelRoundoff > 0 && modelRoundoff <= tolerance / 8))
            return false;
        // Keep the stored section and rail usable by the next operation at the
        // ordinary modeling tolerance, with room for representable evaluation.
        var fittingTolerance = Math.Min(tolerance, Math.Max(1e-8, 8 * modelRoundoff));
        var uMargin = Math.Min(1e-6, fittingTolerance * 256 / cylinder.Radius);
        var hMargin = Math.Min(1e-6, fittingTolerance * 128);
        var windows = new Bounds2d(through.Min - uMargin, -hMargin, through.Max + uMargin, width + hMargin);
        if (!ReadSection(a, out var near, out var form) || !ReadSection(b, out var far, out _))
            return false;
        var domain = new Bounds2d(form.ModeledDomain.U, new(0, width));
        var coneForm = form.Spline.Extract(domain);
        var nearTrim = (BSplineCurve)near.RoundTrim;
        var farTrim = (BSplineCurve)far.RoundTrim;
        var lowStart = nearTrim.ControlPoints[0].X;
        var lowEnd = farTrim.ControlPoints[0].X;
        var highStart = nearTrim.ControlPoints[^1].X;
        var highEnd = farTrim.ControlPoints[^1].X;
        if (!(lowStart < lowEnd && highStart < highEnd))
            return false;
        var low = new ParameterInterval(lowStart, lowEnd);
        var high = new ParameterInterval(highStart, highEnd);
        var floorCurve = coneForm.CreateIsoCurveAtV(0, low);
        var wallCurve = coneForm.CreateIsoCurveAtV(width, high);
        if (!FitsOpenCircularPlanarRail(body, floor, guide, a.Site.First, b.Site.First, floorCurve, tolerance) ||
            !ClearsOpenRoundFaces(body, floorId, wallUse.Face, a.Site.Id, b.Site.Id, coneForm, tolerance))
            return false;
        var wallDomain = wall.ModeledDomain ?? wall.Surface.ActiveSurfaceBounds;
        token.ThrowIfCancellationRequested();
        if (!SurfaceParameterCurves.TryFit(wall.Surface, new(wallCurve, high), out var wallUv, fittingTolerance / 16, wallDomain) ||
            wallUv is not BSplineCurve2d wallTrim || !wallTrim.EmbeddedCurve.TryToBSplineCurve(out var wallTrace) ||
            !CurveGapQueries.TryBoundLiftGapInDomain(wallCurve, wallTrim, wall.Surface, wallDomain, high, fittingTolerance, token,
                out var wallLift, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(wallLift <= fittingTolerance))
            return false;
        var classification = body.ClassifyFaceCurve(wallUse.Face, new CurveOnSurface(wall.Surface, wallTrace, wallDomain), tolerance, token);
        if (classification.Intervals.IsEmpty)
            return false;
        foreach (var part in classification.Intervals)
            if (part.Midpoint.Classification.Location != BrepFacePointLocation.Interior)
                return false;
        var slack = OpenChartRoundoff(high);
        foreach (var contact in classification.IsolatedContacts)
            if (contact.Parameter > high.Min + slack && contact.Parameter < high.Max - slack)
                return false;
        var cylinderRail = new OpenRoundRail(wallUse.Face, wall.Loops[wallUse.LoopIndex], (_, _) => wallTrim);
        if (!TryAssembleOpenRound(body, guide, start, end, PlanarRoundRail(floor), cylinderRail, near, far, coneForm,
                form.Label, out var candidate, contactReach: modelRoundoff, preserveLocalEndClocks: true) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        return true;

        double Angle(Point3d point)
        {
            var local = profileFrame.ToLocal(point);
            return Math.Atan2(local.Y, local.X);
        }

        bool ReadEnd(BrepVertexId vertex, [NotNullWhen(true)] out ConvexCircularRimEnd? site)
        {
            site = null;
            if (!TryReadOpenCap(body, floorId, wallUse.Face, guide, vertex, out var cap) ||
                body.GetFace(cap.Id) is not { Plane: { } plane } owner || owner.ProceduralBlend is not null ||
                Math.Abs(plane.Normal.Dot(axis)) > AngularRoundoff)
                return false;
            var corner = body.GetVertex(vertex).Point;
            var onFloor = cap.FirstEnd.OffsetFrom(corner);
            var up = cap.SecondEnd.OffsetFrom(corner);
            if (!onFloor.TryNormalizeDirection(out var line) || Math.Abs(line.Dot(axis)) > AngularRoundoff ||
                up.Cross(axis).Length > tolerance / 8 || up.Dot(axis) <= width + tolerance ||
                !IsStraight(cap.First, corner, cap.FirstEnd) || !IsStraight(cap.Second, corner, cap.SecondEnd))
                return false;
            var offset = corner.OffsetFrom(center);
            var near = offset.Dot(line);
            var perpendicular = offset.Subtract(line.Scale(near)).Length;
            if (!(perpendicular < radius - tolerance))
                return false;
            var leg = Math.Sqrt((radius - perpendicular) * (radius + perpendicular));
            var station = -near - leg;
            if (!(near < -leg && station > tolerance && station < onFloor.Length - tolerance))
                return false;
            var lowContact = corner.Along(line, station);
            var highContact = corner.Along(axis, width);
            var g0 = plane.GetParameters(corner);
            var g1 = plane.GetParameters(cap.FirstEnd);
            var g2 = plane.GetParameters(highContact);
            if (!((g1.X == g0.X && g2.Y == g0.Y) || (g1.Y == g0.Y && g2.X == g0.X)))
                return false;
            site = new(cap, plane, new(g1, g2), vertex, lowContact, highContact);
            return true;
        }

        bool IsStraight(BrepEdgeId id, Point3d corner, Point3d far)
        {
            var source = body.GetEdge(id);
            return source.StartVertex is { } v && FollowsBoxSegment(source,
                body.GetVertex(v).Point == corner ? corner : far, body.GetVertex(v).Point == corner ? far : corner, tolerance / 8);
        }

        bool ReadSection(ConvexCircularRimEnd site, [NotNullWhen(true)] out OpenRoundEnd? output, out SurfaceSplineForm sectionForm)
        {
            output = null;
            token.ThrowIfCancellationRequested();
            var solved = SurfaceIntersections.IntersectConePlane(cone, windows, site.Plane, site.Window, fittingTolerance / 8);
            sectionForm = solved.Cone;
            if (solved.Curves is not [var piece] || piece.IsTangent || piece.Curve.Degree != 2)
                return false;
            var (spatial, uv, capUv) = (piece.Curve, piece.ConeParameters, piece.PlaneParameters);
            if (uv.ControlPoints[0].Y > uv.ControlPoints[^1].Y)
                (spatial, uv, capUv) = (spatial.Reverse(), uv.Reverse(), capUv.Reverse());
            if (spatial.ControlPoints[0].OffsetFrom(site.Low).Length > modelRoundoff ||
                spatial.ControlPoints[^1].OffsetFrom(site.High).Length > modelRoundoff ||
                Math.Abs(uv.ControlPoints[0].Y) > modelRoundoff || Math.Abs(uv.ControlPoints[^1].Y - width) > modelRoundoff ||
                !ReadClip(site.Site.First, site.Vertex, site.Low, site.Site.FirstEnd, out var firstClip) ||
                !ReadClip(site.Site.Second, site.Vertex, site.High, site.Site.SecondEnd, out var secondClip))
                return false;
            uv = WithOpenTrimEnds(uv, uv.ControlPoints[0] with { Y = 0 }, uv.ControlPoints[^1] with { Y = width });
            output = new(site.Site.Id, site.Site.Loop, site.Site.First, site.Site.Second, spatial, uv, capUv, firstClip,
                secondClip, UsesHeldEndClocks: true);
            return true;
        }

        bool ReadClip(BrepEdgeId id, BrepVertexId vertex, Point3d contact, Point3d far, out OpenRoundShortening shortening)
        {
            shortening = default;
            var original = body.GetEdge(id);
            var atStart = original.StartVertex == vertex;
            var pivot = body.GetVertex(vertex).Point;
            var side = far.OffsetFrom(pivot);
            var fraction = contact.OffsetFrom(pivot).Dot(side) / side.LengthSquared;
            var split = original.Interval.Evaluate(atStart ? fraction : 1 - fraction);
            if (!(original.Interval.Min < split && split < original.Interval.Max) ||
                original.Curve.Evaluate(split).OffsetFrom(contact).Length > modelRoundoff)
                return false;
            var clock = atStart ? new ParameterInterval(split, original.Interval.Max) : new(original.Interval.Min, split);
            shortening = new(original.Curve, original.Curve, clock, PreserveRayTraversal: true);
            return true;
        }
    }
}
