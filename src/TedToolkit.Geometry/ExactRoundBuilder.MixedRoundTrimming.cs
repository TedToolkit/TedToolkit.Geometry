// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts trimming the rail curves and end ribs in SolidCore's blend/fillet_geom/p5.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal sealed record MixedRoundTrimmedEnd(BrepVertexId OriginalVertex, BrepFaceId Cap, BrepEdgeId CapCommonEdge,
    BrepEdgeId CapWallEdge, BrepEdgeId CommonRail, BrepEdgeId WallRail, BrepEdgeId Rib, BSplineCurve CapParameters, BrepFace CapSupport);

internal sealed record MixedRoundTrimming(Brep Shell, MixedRoundTrimmedEnd Convex, MixedRoundTrimmedEnd Concave);

public static partial class ExactRoundBuilder
{
    internal static bool TryTrimMixedBlend(Brep body, MixedRoundPreparation preparation, double tolerance,
        [NotNullWhen(true)] out MixedRoundTrimming? trimming)
    {
        trimming = null;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        try
        {
            var ring = preparation.Ring;
            if (!TryReadMixedCap(body, ring, ring.Convex, ring.ConvexWall, tolerance, out var convexEnd) ||
                !TryReadMixedCap(body, ring, ring.Concave, ring.ConcaveWall, tolerance, out var concaveEnd))
                return false;

            var convex = preparation.Convex;
            var concave = preparation.Concave;
            var chamfer = preparation.ChamferCharts;
            var lower = chamfer?.Convex ?? convex.Surface;
            var upper = chamfer?.Concave ?? concave.Surface;
            var plane1 = OpenBlendPlane(convexEnd.Face.Chart);
            var straight = SurfaceIntersections.FitCylindricalRulingSection(lower.CreateIsoCurveAtU(0), 0,
                convex.Centerline.End.OffsetFrom(convex.Centerline.Start), false, plane1, convexEnd.Face.Inward, tolerance / 4);
            var plane2 = OpenBlendPlane(concaveEnd.Face.Chart);
            var (rib, uv, onCap, label) = ReadCircularCap();
            if (!FitsMixedCap(convexEnd, straight.Curve, straight.CylinderParameters, lower, false, tolerance) ||
                !FitsMixedCap(concaveEnd, rib, uv, upper, true, tolerance, rectangular: chamfer.HasValue))
                return false;

            var corner = preparation.Corner;
            var vertices = new List<BrepVertex>(corner.Vertices.ToArray());
            var edges = new List<BrepEdge>(corner.Edges.ToArray());
            var loops = new List<BrepLoop>(corner.Loops.ToArray());
            var faces = new List<BrepFace>(corner.Faces.ToArray());
            var sides = new List<BrepFaceUse>(corner.Shells[0].Faces.ToArray());
            if (!AddBlend(0, lower, chamfer.HasValue ? null : new CylinderFaceLabel(convex.Cylinder.Frame, convex.Cylinder.Radius),
                    MixedCornerEdge.ConvexTrim, convexEnd, straight.Curve, straight.CylinderParameters, straight.PlaneParameters,
                    out var first) ||
                !AddBlend(1, upper, label, MixedCornerEdge.ConcaveTrim, concaveEnd, rib, uv, onCap, out var second))
                return false;

            var sheet = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(),
                [new(new(0), sides.ToArray())], [new(true, [new(0)])]);
            trimming = new(sheet, first, second);
            return true;

            (BSplineCurve Rib, BSplineCurve Parameters, BSplineCurve OnCap, IBrepFaceLabel Label) ReadCircularCap()
            {
                var vertex = body.GetVertex(concaveEnd.Vertex).Point;
                if (chamfer.HasValue)
                {
                    var section = SurfaceIntersections.FitExtendedTangentConeEnd(upper, vertex, plane2,
                        concaveEnd.Face.Inward, tolerance / 4);
                    var first = concave.FirstRail.Circle;
                    var second = concave.SecondRail.Circle;
                    var height = second.Center.OffsetFrom(first.Center).Dot(first.Frame.ZAxis);
                    if (Math.Abs(height) <= tolerance)
                        throw new ArithmeticException("The circular chamfer needs distinct axial rail stations.");
                    var angle = Math.Atan((second.Radius - first.Radius) / height);
                    if (!upper.LiesOnAnalyticSupport(new ConeSurface3d(first.Frame, first.Radius, angle)))
                        throw new ArithmeticException("The chamfer chart is not on its conical support.");
                    return (section.Curve, section.ConeParameters, section.PlaneParameters,
                        new ConeFaceLabel(first.Frame, first.Radius, angle));
                }

                var bounds = new Bounds2d(concaveEnd.Face.Chart.U, concaveEnd.Face.Chart.V);
                foreach (var control in upper.ControlPoints)
                    bounds = bounds.Include(concaveEnd.Face.Chart.ParametersOf(control));
                var round = SurfaceIntersections.FitExtendedTangentTorusEnd(concave, vertex, plane2, bounds, tolerance / 4);
                return (round.Curve, round.TorusParameters, round.PlaneParameters, concave.SurfaceLabel);
            }

            bool AddBlend(int patchIndex, BSplineSurface surface, IBrepFaceLabel? label, MixedCornerEdge contact, MixedCap cap,
                BSplineCurve rib, BSplineCurve uv, BSplineCurve onCap, [NotNullWhen(true)] out MixedRoundTrimmedEnd? result)
            {
                result = null;
                var patch = faces[patchIndex];
                if (patch.SurfaceLabel is not MixedCornerFaceLabel mixed ||
                    !mixed.Definition.RoundParameters.TryToBSplineCurve(out var trim))
                    return false;
                var (planeEnd, wallEnd) = (uv.ControlPoints[0], uv.ControlPoints[^1]);
                var (crossing, wallStart) = (trim.ControlPoints[0], trim.ControlPoints[^1]);
                var left = planeEnd.X < crossing.X && wallEnd.X < wallStart.X;
                var right = planeEnd.X > crossing.X && wallEnd.X > wallStart.X;
                if ((!left && !right) || !Separated(uv, trim, left))
                    return false;
                var shared = new BrepEdgeId((int)contact);
                var join = edges[shared.Index];
                var planeVertex = new BrepVertexId(vertices.Count);
                vertices.Add(new(rib.ControlPoints[0]));
                var wallVertex = new BrepVertexId(vertices.Count);
                vertices.Add(new(rib.ControlPoints[^1]));
                var top = AddRail(planeEnd, crossing, planeVertex, join.StartVertex!.Value);
                var side = AddRail(wallEnd, wallStart, wallVertex, join.EndVertex!.Value);
                var end = AddEdge(rib, planeVertex, wallVertex);
                var use = new BrepEdgeUse(shared, !left, trim);
                var endUse = new BrepEdgeUse(end, left, uv);
                BrepEdgeUse[] boundary = left
                    ? [top, use, side with { IsReversed = true }, endUse]
                    : [top with { IsReversed = true }, endUse, side, use];
                var repeated = loops[patch.Loops[0].Index].Edges.ToArray().Single(edge => edge.Edge == shared);
                var reverseFace = use.IsReversed == (repeated.IsReversed ^ patch.FirstSideIsReversed);
                if (reverseFace)
                {
                    // Keep the chart orientation consistent with the open shell.
                    surface = surface.SwapUV();
                    Array.Reverse(boundary);
                    for (var i = 0; i < boundary.Length; i++)
                    {
                        var edgeUse = boundary[i];
                        var parameterCurve = (BSplineCurve)edgeUse.ParameterCurve;
                        var points = Array.ConvertAll(parameterCurve.ControlPoints.ToArray(), point => new Point3d(point.Y, point.X, 0));
                        boundary[i] = edgeUse with { IsReversed = !edgeUse.IsReversed,
                            ParameterCurve = new BSplineCurve(parameterCurve.Degree, points, parameterCurve.Knots, parameterCurve.Weights) };
                    }
                }
                var face = new BrepFaceId(faces.Count);
                faces.Add(new(surface, [new(loops.Count)], firstSideIsReversed: false, surfaceLabel: label));
                loops.Add(new(boundary));
                sides.Add(new(face, false));
                sides.Add(new(face, true));

                var support = cap.Body.GetFace(cap.Site.Id);
                var capBounds = support.Surface.ActiveSurfaceBounds;
                foreach (var control in onCap.ControlPoints)
                    capBounds = capBounds.Include(new Point2d(control.X, control.Y));
                var capFace = new BrepFace(OpenBlendPlane(cap.Face.Chart), capBounds, [cap.Site.Loop],
                    support.FirstSideIsReversed, support.MassAttribute);
                result = new(cap.Vertex, cap.Site.Id, cap.Site.First, cap.Site.Second, top.Edge, side.Edge, end, onCap, capFace);
                return true;

                BrepEdgeUse AddRail(Point3d a, Point3d b, BrepVertexId start, BrepVertexId end)
                {
                    var curve = surface.CreateIsoCurveAtV(a.Y, new(a.X, b.X));
                    if (a.X > b.X)
                        curve = curve.Reverse();
                    return new(AddEdge(curve.Reparameterize(new(0, 1)), start, end), false, new LineSegment3d(a, b).ToBSplineCurve());
                }
            }

            BrepEdgeId AddEdge(BSplineCurve curve, BrepVertexId start, BrepVertexId end)
            {
                var id = new BrepEdgeId(edges.Count);
                edges.Add(new(curve, new(curve.DomainStart, curve.DomainEnd), start, end));
                return id;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private sealed record MixedCap(BrepVertexId Vertex, OpenCapSite Site, PlanarTaperFace Face, Brep Body);

    private static bool TryReadMixedCap(Brep body, MixedRoundRing ring, BrepEdgeId edge, BrepFaceId wall, double tolerance,
        [NotNullWhen(true)] out MixedCap? cap)
    {
        cap = null;
        var guide = body.GetEdge(edge);
        var end = guide.StartVertex == ring.Vertex ? guide.EndVertex!.Value : guide.StartVertex!.Value;
        if ((!TryReadOpenCap(body, ring.Common, wall, edge, end, out var site) &&
             (edge != ring.Concave || !TryReadMixedContinuedCap(body, ring.Common, wall, edge, end, out site))) ||
            !TryChartOpenBlendPlanes(body, [site.Id], tolerance, out var charted) ||
            !body.TryReadRadialFaceSides(ring.Common, site.Id, out _, out var side, requireMaterial: true) ||
            !TryReadPlanarRoundFace(charted, side, tolerance, out var face))
            return false;
        cap = new(end, site, face, charted);
        return true;
    }

    private static bool TryReadMixedContinuedCap(Brep body, BrepFaceId common, BrepFaceId wall, BrepEdgeId selected, BrepVertexId vertex,
        [NotNullWhen(true)] out OpenCapSite? site)
    {
        site = null;
        var sectors = new List<MixedEdgeSector>(3);
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = new BrepEdgeId(i);
            if (edge == selected || !Touches(body.Edges[i], vertex))
                continue;
            if (sectors.Count == 3 || !IsOpen(body.Edges[i]) || !TryReadSector(body, edge, out var sector))
                return false;
            sectors.Add(sector);
        }
        var first = sectors.Where(sector => sector.Contains(common)).ToArray();
        var second = sectors.Where(sector => sector.Contains(wall)).ToArray();
        if (sectors.Count != 3 || first.Length != 1 || second.Length != 1 || first[0].Edge == second[0].Edge)
            return false;
        var cap = first[0].Other(common);
        var between = second[0].Other(wall);
        var remaining = sectors.Single(sector => sector.Edge != first[0].Edge && sector.Edge != second[0].Edge);
        if (!remaining.Contains(cap) || !remaining.Contains(between) || cap == between || body.GetFace(cap).Loops.Length != 1)
            return false;
        site = new(cap, body.GetFace(cap).Loops[0], first[0].Edge, second[0].Edge, Far(first[0].Edge), Far(second[0].Edge));
        return true;

        Point3d Far(BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            return body.GetVertex(edge.StartVertex == vertex ? edge.EndVertex!.Value : edge.StartVertex!.Value).Point;
        }
    }

    private static bool FitsMixedCap(MixedCap end, BSplineCurve rib, BSplineCurve trim,
        BSplineSurface surface, bool concave, double tolerance, bool rectangular = false)
    {
        var body = end.Body;
        var vertex = body.GetVertex(end.Vertex).Point;
        var planeContact = rib.ControlPoints[0];
        var wallContact = rib.ControlPoints[^1];
        var a = trim.ControlPoints[0];
        var b = trim.ControlPoints[^1];
        if (!(Math.Abs(a.Y) <= AngularRoundoff && Math.Abs(1 - b.Y) <= AngularRoundoff) ||
            !FollowsOriginalBoundary(end.Site.First, end.Site.FirstEnd) ||
            !FollowsOriginalBoundary(end.Site.Second, end.Site.SecondEnd) ||
            !IsOnSegment(planeContact, vertex, end.Site.FirstEnd, tolerance) ||
            !CheckCylindricalEndLift(surface, trim, rib, tolerance))
            return false;
        var ray = end.Site.SecondEnd.OffsetFrom(vertex);
        var offset = wallContact.OffsetFrom(vertex);
        if (!ray.TryNormalizeDirection(out var tangent) || offset.Cross(tangent).Length > tolerance / 2 ||
            !(offset.Length > tolerance))
            return false;
        var adjacentToCap = end.Face.Uses.Any(use => use.Edge == end.Site.Second);
        var station = offset.Dot(tangent);
        if (concave && adjacentToCap ? station >= -tolerance : !(station > tolerance && station < ray.Length - tolerance))
            return false;
        return FitsPlanarEndCut(body, end.Face, vertex, planeContact, wallContact, rib, tolerance,
            concave ? BrepFacePointLocation.Outside : BrepFacePointLocation.Interior, rectangular);

        bool FollowsOriginalBoundary(BrepEdgeId id, Point3d far)
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex == end.Vertex ? FollowsBoxSegment(edge, vertex, far, tolerance) :
                FollowsBoxSegment(edge, far, vertex, tolerance);
        }
    }

    private static bool Separated(BSplineCurve cap, BSplineCurve corner, bool capBefore)
    {
        var a = ParameterInterval.Empty;
        var b = ParameterInterval.Empty;
        foreach (var point in cap.ControlPoints)
            a = a.Include(point.X);
        foreach (var point in corner.ControlPoints)
            b = b.Include(point.X);
        return capBefore ? a.Max < b.Min : b.Max < a.Min;
    }
}
