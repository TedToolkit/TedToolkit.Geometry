// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar end sections of a straight-spine round in blend/fillet_corner/topology/nx1_end.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundTwoCylinderAxialEdge(Brep stock, BrepEdgeRound round, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId made)
    {
        rounded = null;
        made = default;
        if ((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length, stock.Loops.Length) != (4, 6, 4, 4) ||
            stock.Shells.Length != 2 || !(round.Radius > tolerance && stock.Tolerance > 0) ||
            !HasBoundedTwoCylinderStock(stock) || !stock.IsManifoldSolid || stock.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            token.ThrowIfCancellationRequested();
            var reach = Math.Min(tolerance, stock.Tolerance);
            var guide = stock.GetEdge(round.Edge);
            if (guide is not { CurveLabel: null, MassAttribute: null, RayTraversalIsReversed: false,
                    StartVertex: { } start, EndVertex: { } end } || start == end ||
                stock.GetVertex(start).MassAttribute is not null || stock.GetVertex(end).MassAttribute is not null ||
                stock.GetRadialEdgeUses(round.Edge) is not [var a, var b] || a.Face == b.Face)
                return false;
            var from = stock.GetVertex(start).Point;
            var to = stock.GetVertex(end).Point;
            if (!FollowsBoxSegment(guide, from, to, reach) || !to.OffsetFrom(from).TryNormalizeDirection(out var axis) ||
                !TryReadTwoCylinderWall(stock.GetFace(a.Face), axis, out var first) ||
                !TryReadTwoCylinderWall(stock.GetFace(b.Face), axis, out var second) ||
                !HoldsOppositeTwoCylinderSeam(stock, round.Edge, a.Face, b.Face, axis, reach) ||
                stock.GetEdgeConvexityAtVertex(round.Edge, start, 1e-6) is not false ||
                stock.GetEdgeConvexityAtVertex(round.Edge, end, 1e-6) is not false ||
                !TryReadOpenCap(stock, a.Face, b.Face, round.Edge, start, out var atStart) ||
                !TryReadOpenCap(stock, a.Face, b.Face, round.Edge, end, out var atEnd) || atStart.Id == atEnd.Id)
                return false;

            var startCap = stock.GetFace(atStart.Id);
            var endCap = stock.GetFace(atEnd.Id);
            if (!TryReadTwoCylinderCap(startCap, axis, out var firstChart) ||
                !TryReadTwoCylinderCap(endCap, axis, out var secondChart) ||
                !TryCreateStraightRound(new(first, round.Radius), new(second, round.Radius), from, to, out var patch, reach) ||
                !TryReadTwoCylinderEnd(stock, atStart, start, firstChart, patch.Surface, atEnd: false, reach, out var near) ||
                !TryReadTwoCylinderEnd(stock, atEnd, end, secondChart, patch.Surface, atEnd: true, reach, out var far) ||
                !TryReadTwoCylinderRail(stock, a, atStart.First, atEnd.First, near.First.HeldClock!.Value, far.First.HeldClock!.Value,
                    patch.FirstRail, reach, out var railA) ||
                !TryReadTwoCylinderRail(stock, b, atStart.Second, atEnd.Second, near.Second.HeldClock!.Value, far.Second.HeldClock!.Value,
                    patch.SecondRail, reach, out var railB) ||
                !stock.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !TryAssembleOpenRound(stock, round.Edge, start, end, railA, railB, near, far, patch.Surface,
                    new CylinderFaceLabel(patch.Cylinder.Frame, patch.Cylinder.Radius), out var candidate,
                    contactReach: reach, preserveLocalEndClocks: true))
                return false;

            var full = candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token);
            if (!full.IsValid)
            {
                if (!TryCoverNewTwoCylinderContacts(candidate, full, stock.Vertices.Length, reach, token, out var covered) ||
                    !covered.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                    return false;
                candidate = covered;
            }
            if (!candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            BrepEdgeId[] edited = [round.Edge, atStart.First, atStart.Second, atEnd.First, atEnd.Second,
                new(stock.Edges.Length), new(stock.Edges.Length + 1), new(stock.Edges.Length + 2)];
            foreach (var edge in edited)
                if (!candidate.TryBoundEdgeTrimGap(edge, reach, out _, token))
                    return false;

            token.ThrowIfCancellationRequested();
            rounded = candidate;
            made = new(stock.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryCoverNewTwoCylinderContacts(Brep body, BrepValidationReport full, int firstNewVertex, double reach,
        CancellationToken token, [NotNullWhen(true)] out Brep? covered)
    {
        covered = null;
        if (!full.GeometryChecked || full.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps || gaps.Issues.IsEmpty ||
            full.Findings.Any(finding => finding.Severity != BrepValidationSeverity.Warning &&
                (finding.Kind != BrepValidationKind.ToleranceGap || finding.Entity != BrepTopologyEntity.Vertex ||
                    finding.Index < firstNewVertex)))
            return false;

        var vertices = body.Vertices.ToArray();
        foreach (var issue in gaps.Issues)
        {
            token.ThrowIfCancellationRequested();
            if (issue.Vertex is not { } id || id.Index < firstNewVertex ||
                issue.Kind is not (BrepToleranceGapKind.StartVertexEdge or BrepToleranceGapKind.EndVertexEdge or
                    BrepToleranceGapKind.StartVertexFace or BrepToleranceGapKind.EndVertexFace))
                return false;

            var atEnd = issue.Kind is BrepToleranceGapKind.EndVertexEdge or BrepToleranceGapKind.EndVertexFace;
            var occurrence = issue.Occurrence;
            if (body.GetEdgeUseVertexGap(occurrence, atEnd) is not { FaceFoot: { } foot } sample ||
                sample.Vertex != id ||
                !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, sample.EdgePoint, out var spatial) ||
                !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, foot.Point, out var projected))
                return false;

            var face = body.GetFace(occurrence.Face);
            var trim = body.GetLoop(face.Loops[occurrence.LoopIndex]).GetTrim(occurrence.TrimIndex);
            var uv = body.EvaluateParameterTrim(trim, atEnd ? 1 : 0);
            var lifted = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
            if (!CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, lifted, out var endpoint))
                return false;

            // The stored zone is a diameter. Cover only the measured local vertex gap.
            var edgeGap = Math.Max(spatial, sample.EdgeDistance);
            var faceGap = Math.Max(Math.Max(projected, foot.Distance), endpoint);
            var diameter = Math.BitIncrement(2 * Math.Max(issue.Distance, Math.Max(edgeGap, faceGap)));
            if (!(diameter <= reach))
                return false;
            var vertex = vertices[id.Index];
            if (diameter > vertex.Tolerance)
                vertices[id.Index] = vertex with { Tolerance = diameter };
        }

        var radial = Enumerable.Range(0, body.Edges.Length).Select(body.GetAuthoredRadialUses).ToArray();
        covered = new Brep(vertices, body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), radial.Any(uses => uses is not null) ? radial : null,
            tolerance: body.Tolerance);
        return true;
    }

    private static bool HasBoundedTwoCylinderStock(Brep stock)
    {
        foreach (var face in stock.Faces)
            if (face.Loops.Length != 1 || !SmallSpline(face.NurbsForm) || !SmallSpline(face.Surface))
                return false;
        foreach (var edge in stock.Edges)
            if (!SmallCarrier(edge.Curve) || edge.CurveLabel is { } label && !SmallCarrier(label))
                return false;
        foreach (var loop in stock.Loops)
        {
            if (loop.TrimCount is not (2 or 4) || loop.Edges.Length != loop.TrimCount)
                return false;
            foreach (var use in loop.Edges)
                if (!SmallCarrier(use.ParameterCurve))
                    return false;
        }
        return true;

        static bool SmallSpline(BSplineSurface spline) =>
            spline.DegreeU <= 3 && spline.DegreeV <= 3 && spline.ControlPoints.Length <= 32;

        static bool SmallCarrier(ICurve3d curve)
        {
            for (var depth = 0; depth <= 3; depth++)
            {
                if (curve is BoundedUvCurve bounded)
                    curve = bounded.Source;
                else if (curve is NormalizedCurveSpan normalized && normalized.ReadFullSourceClock() is { } full)
                    curve = full.Curve;
                else
                    return curve switch
                    {
                        Line3d or LineSegment3d or Circle3d or CircularArc3d => true,
                        BSplineCurve spline => spline.Degree <= 3 && spline.ControlPoints.Length <= 12,
                        BSplineCurve2d spline => spline.Degree <= 3 && spline.ControlPoints.Length <= 12,
                        HomogeneousBSplineCurve spline => spline.Degree <= 3 && spline.ControlPoints.Length <= 12,
                        HomogeneousBSplineCurve2d spline => spline.Degree <= 3 && spline.ControlPoints.Length <= 12,
                        _ => false,
                    };
            }
            return false;
        }
    }

    private static bool HoldsOppositeTwoCylinderSeam(Brep stock, BrepEdgeId selected, BrepFaceId first, BrepFaceId second,
        Vector3d axis, double reach)
    {
        var firstEdges = stock.GetFaceEdgeIds(first);
        var secondEdges = stock.GetFaceEdgeIds(second);
        var shared = firstEdges.Intersect(secondEdges).Where(id => id != selected).ToArray();
        if (shared is not [var seam] || stock.GetEdge(seam) is not { StartVertex: { } start, EndVertex: { } end } || start == end)
            return false;
        var from = stock.GetVertex(start).Point;
        var to = stock.GetVertex(end).Point;
        return FollowsBoxSegment(stock.GetEdge(seam), from, to, reach) &&
            to.OffsetFrom(from).Cross(axis).Length <= reach;
    }

    private static bool TryReadTwoCylinderWall(BrepFace wall, Vector3d axis,
        [NotNullWhen(true)] out CylinderSurface3d? support)
    {
        support = null;
        if (wall is not { SurfaceLabel: CylinderFaceLabel label, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, Loops.Length: 1 } || label.Frame.ZAxis.Cross(axis).Length > AngularRoundoff)
            return false;
        var cylinder = new CylinderSurface3d(label.Frame, label.Radius);
        if (!wall.Surface.LiesOnAnalyticSupport(cylinder))
            return false;
        support = cylinder;
        return true;
    }

    private static bool TryReadTwoCylinderCap(BrepFace cap, Vector3d axis, out AffineSurfaceChart chart)
    {
        chart = default;
        return cap is { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, Loops.Length: 1 } && AffineSurfaceChart.TryCreate(cap.Surface, out chart) &&
            chart.Frame.ZAxis.Cross(axis).Length <= AngularRoundoff;
    }

    private static bool TryReadTwoCylinderEnd(Brep stock, OpenCapSite cap, BrepVertexId vertex, AffineSurfaceChart chart,
        BSplineSurface band, bool atEnd, double reach, [NotNullWhen(true)] out OpenRoundEnd? result)
    {
        result = null;
        var box = band.ActiveSurfaceBounds;
        var station = atEnd ? box.U.Max : box.U.Min;
        var cut = band.CreateIsoCurveAtU(station);
        var capLoop = stock.GetLoop(cap.Loop);
        if (capLoop.Edges.Length != 2 ||
            !TryProjectStraightCliffTrim(cut, chart, reach, out var capTrim) ||
            !TryClipTwoCylinderCapArc(stock.GetEdge(cap.First), vertex, cut.ControlPoints[0], reach, out var first) ||
            !TryClipTwoCylinderCapArc(stock.GetEdge(cap.Second), vertex, cut.ControlPoints[^1], reach, out var second))
            return false;
        var rib = new LineSegment3d(new(station, box.V.Min, 0), new(station, box.V.Max, 0));
        result = new(cap.Id, cap.Loop, cap.First, cap.Second, cut, rib, capTrim,
            HoldCapArc(cap.First, first), HoldCapArc(cap.Second, second), UsesHeldEndClocks: true);
        return true;

        OpenRoundShortening HoldCapArc(BrepEdgeId id, ParameterInterval retained)
        {
            var uv = capLoop.Edges.ToArray().Single(use => use.Edge == id).ParameterCurve;
            return new(stock.GetEdge(id).Curve, new BoundedUvCurve(uv, retained), retained);
        }
    }

    private static bool TryClipTwoCylinderCapArc(BrepEdge edge, BrepVertexId vertex, Point3d contact, double reach,
        out ParameterInterval clipped)
    {
        clipped = default;
        var fromStart = edge.StartVertex == vertex;
        if (edge.MassAttribute is not null || !fromStart && edge.EndVertex != vertex ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } form ||
            form.DomainStart != edge.Interval.Min || form.DomainEnd != edge.Interval.Max)
            return false;
        var roots = form.SolvePoint(contact, new(CurvePointQuery.Intersect, reach / 16));
        if (roots is not [var root] || root.IsRange || !(edge.Interval.Min < root.Parameters.Min &&
                root.Parameters.Min < edge.Interval.Max && root.Distance <= reach / 16))
            return false;
        var at = edge.Curve.Evaluate(root.Parameters.Min, fromStart ? SplineKnotSide.Right : SplineKnotSide.Left);
        if (!CurveGapQueries.TryBoundPointDistance(at, contact, out var distance) || distance > reach / 16)
            return false;
        clipped = fromStart ? new ParameterInterval(root.Parameters.Min, edge.Interval.Max) :
            new ParameterInterval(edge.Interval.Min, root.Parameters.Min);
        return true;
    }

    private static bool TryReadTwoCylinderRail(Brep body, BrepEdgeUseReference guideUse,
        BrepEdgeId atStart, BrepEdgeId atEnd, ParameterInterval firstCut, ParameterInterval lastCut, LineSegment3d rail, double reach,
        [NotNullWhen(true)] out OpenRoundRail? result)
    {
        result = null;
        var wall = body.GetFace(guideUse.Face);
        var rimId = wall.Loops[0];
        var loop = body.GetLoop(rimId);
        var surface = wall.Surface;
        if (loop.TrimCount != 4 || loop.Edges.Length != 4 ||
            !TryReadOpenIsoTrim(surface, loop.GetTrim(guideUse.TrimIndex).ParameterCurve, out var a, out var b))
            return false;

        var fixedU = a.X == b.X;
        var bounds = surface.ActiveSurfaceBounds;
        var transverse = fixedU ? bounds.U : bounds.V;
        var originalStation = fixedU ? a.X : a.Y;
        var first = ReadContactUv(atStart, firstCut, rail.Start);
        var last = ReadContactUv(atEnd, lastCut, rail.End);
        var newStation = fixedU ? first.X : first.Y;
        var atLast = fixedU ? last.X : last.Y;
        var alongStart = fixedU ? first.Y : first.X;
        var alongEnd = fixedU ? last.Y : last.X;
        if (!(transverse.Min < newStation && newStation < transverse.Max) || newStation == originalStation ||
            Math.Abs(newStation - atLast) > OpenChartRoundoff(transverse) || alongStart == alongEnd)
            return false;
        var along = new ParameterInterval(Math.Min(alongStart, alongEnd), Math.Max(alongStart, alongEnd));
        var iso = fixedU ? surface.CreateIsoCurveAtU(newStation, along) : surface.CreateIsoCurveAtV(newStation, along);
        if (alongEnd < alongStart)
            iso = iso.Reverse();
        if (!iso.FitsAlignedCurve(rail.ToBSplineCurve(), reach))
            return false;
        var endUv = fixedU ? new Point3d(newStation, last.Y, 0) : new(last.X, newStation, 0);
        var railTrim = new LineSegment3d(first, endUv);
        result = new(guideUse.Face, rimId, (_, _) => railTrim);
        return true;

        Point3d ReadContactUv(BrepEdgeId id, ParameterInterval cut, Point3d contact)
        {
            var edge = body.GetEdge(id);
            var clock = cut.Min == edge.Interval.Min ? cut.Max : cut.Min;
            var use = loop.Edges.ToArray().Single(occurrence => occurrence.Edge == id);
            var uv = use.ParameterCurve.Evaluate(clock);
            if (surface.Evaluate(uv.X, uv.Y).OffsetFrom(contact).Length > reach)
                throw new ArithmeticException("The clipped cap arc does not hold the cylinder contact.");
            return uv;
        }
    }
}
