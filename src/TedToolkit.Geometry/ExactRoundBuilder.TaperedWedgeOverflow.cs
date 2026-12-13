// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the continued rail of the tapered-face case in solidcore-ops/tests/blend_room.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundConstantLawOverTaperedWedge(Brep body, BrepEdgeId selected, double radius, double tolerance,
        [NotNullWhen(true)] out Brep? rounded, CancellationToken token = default)
    {
        rounded = null;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (5, 9, 6, 5) ||
            !(radius > tolerance && double.IsFinite(radius)))
            return false;
        var reach = Math.Min(tolerance, body.Tolerance);
        if (!(reach > 0 && double.IsFinite(reach)))
            return false;

        try
        {
            if (!TryReadTaperFaces(body, reach, out var faces) || !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return false;
            var guide = body.GetEdge(selected);
            if (guide is not { StartVertex: { } start, EndVertex: { } end, CurveLabel: null, MassAttribute: null } ||
                body.GetVertex(start).MassAttribute is not null || body.GetVertex(end).MassAttribute is not null)
                return false;
            var adjacent = faces.Where(face => face.Uses.Any(use => use.Edge == selected)).ToArray();
            if (adjacent.Length != 2)
                return false;
            var (top, front) = (adjacent[0], adjacent[1]);
            if (top.Uses.Length != 3)
                (top, front) = (front, top);
            if (top.Uses.Length != 3 || front.Uses.Length != 4 ||
                !TryReadPlanarRoundCap(body, faces, top, front, selected, start, out var near) ||
                !TryReadPlanarRoundCap(body, faces, top, front, selected, end, out var far) ||
                near.Face.Id == far.Face.Id || near.Face.Uses.Length != 4 || far.Face.Uses.Length != 4 ||
                near.FirstEnd != far.FirstEnd)
                return false;

            var origin = body.GetVertex(start).Point;
            var tip = body.GetVertex(end).Point;
            // Select the square end independently of the authored direction of the guide.
            if (Math.Abs(near.FirstEnd.OffsetFrom(origin).Dot(tip.OffsetFrom(origin))) >
                Math.Abs(far.FirstEnd.OffsetFrom(tip).Dot(tip.OffsetFrom(origin))))
            {
                (start, end) = (end, start);
                (near, far) = (far, near);
                (origin, tip) = (tip, origin);
            }
            if (!tip.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var axis) ||
                !near.FirstEnd.OffsetFrom(origin).TryGetLengthAndDirection(out var width, out var across) ||
                !near.SecondEnd.OffsetFrom(origin).TryGetLengthAndDirection(out var height, out var down))
                return false;
            var span = Math.Max(length, Math.Max(width, height));
            var roundoff = Math.Min(reach / 16, span * CertifiedGeometry.Gamma(256));
            if (!(roundoff > 0 && 8 * roundoff < radius && radius < Math.Min(width, height) - 8 * roundoff) ||
                Math.Abs(axis.Dot(across)) > AngularRoundoff || Math.Abs(axis.Dot(down)) > AngularRoundoff ||
                Math.Abs(across.Dot(down)) > AngularRoundoff || top.Inward.Dot(down) < 1 - AngularRoundoff ||
                front.Inward.Dot(across) < 1 - AngularRoundoff || near.Face.Inward.Dot(axis) < 1 - AngularRoundoff)
                return false;

            var bottom = faces.Single(face => face.Id != top.Id && face.Id != front.Id && face.Id != near.Face.Id && face.Id != far.Face.Id);
            if (bottom.Uses.Length != 3 || bottom.Inward.Dot(down) > -1 + AngularRoundoff ||
                !Close(far.SecondEnd, tip.Along(down, height)) ||
                !bottom.Corners.Any(point => Close(point, near.FirstEnd.Along(down, height))) ||
                !bottom.Corners.Contains(near.SecondEnd) || !bottom.Corners.Contains(far.SecondEnd))
                return false;

            foreach (var face in faces)
            {
                if (body.GetFace(face.Id) is { ProceduralBlend: not null } or { ProceduralSweep: not null } or
                    { DraftedSurface: not null } or { OffsetDefinition: not null })
                    return false;
                if (face.Chart.Resolution > reach / 16 || !Supports(face, body.Vertices.ToArray().Select(vertex => vertex.Point)))
                    return false;
            }

            var shorter = length * ((width - radius) / width);
            if (!(shorter > 8 * roundoff && length - shorter > 8 * roundoff))
                return false;
            // In local coordinates the far wall is x/L + y/W = 1. Project each
            // meridian pole along x to that wall. The shared rational weights
            // retain the exact ellipse and keep every axial ruling positive.
            Point3d[] first = [origin.Along(across, radius), origin, origin.Along(down, radius)];
            Point3d[] last = [first[0].Along(axis, shorter), tip, first[2].Along(axis, length)];
            if (!faces.All(face => Supports(face, first) && Supports(face, last)) ||
                last.Any(point => Math.Abs(point.OffsetFrom(far.Face.Corners[0]).Dot(far.Face.Inward)) > roundoff) ||
                !Frame3d.TryCreateFromStep(origin.Along(across, radius).Along(down, radius), axis, down.Scale(-1), out var circle))
                return false;

            var middleWeight = Math.Sqrt(.5);
            var surface = new BSplineSurface(1, 2, [.. first, .. last], [0, 0, 1, 1], [0, 0, 0, 1, 1, 1],
                [1, middleWeight, 1, 1, middleWeight, 1]);
            var label = new CylinderFaceLabel(circle, radius);
            if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
                return false;
            return TryAssembleTaperedWedgeOverflow(body, selected, top, front, near, far, start, end,
                surface, label, reach, roundoff, token, out rounded);

            bool Close(Point3d actual, Point3d expected) =>
                CurveGapQueries.TryBoundPointDistance(actual, expected, out var gap) && gap <= roundoff;

            bool Supports(PlanarTaperFace face, IEnumerable<Point3d> points)
            {
                var anchor = new RoundedVector3d(face.Corners[0]);
                var inward = new RoundedVector3d(face.Inward);
                return points.All(point => (new RoundedVector3d(point) - anchor).Dot(inward).Low >= -roundoff);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryAssembleTaperedWedgeOverflow(Brep body, BrepEdgeId selected, PlanarTaperFace top, PlanarTaperFace front,
        PlanarTaperCap near, PlanarTaperCap far, BrepVertexId nearTop, BrepVertexId farFront, BSplineSurface surface,
        CylinderFaceLabel label, double reach, double roundoff, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var nearFront = new BrepVertexId(body.Vertices.Length);
        var farTop = new BrepVertexId(nearFront.Index + 1);
        var vertices = new BrepVertex[body.Vertices.Length + 2];
        body.Vertices.CopyTo(vertices);
        vertices[nearTop.Index] = new(surface.ControlPoints[0]);
        vertices[nearFront.Index] = new(surface.ControlPoints[2]);
        vertices[farTop.Index] = new(surface.ControlPoints[3]);
        vertices[farFront.Index] = new(surface.ControlPoints[5]);

        var nearArc = new BrepEdgeId(body.Edges.Length);
        var frontRail = new BrepEdgeId(nearArc.Index + 1);
        var farArc = new BrepEdgeId(frontRail.Index + 1);
        var edges = new BrepEdge[body.Edges.Length + 3];
        body.Edges.CopyTo(edges);
        var startsNear = body.GetEdge(selected).StartVertex == nearTop;
        var topRail = surface.CreateIsoCurveAtV(0);
        edges[selected.Index] = startsNear ? MakeEdge(topRail, nearTop, farTop) : MakeEdge(topRail.Reverse(), farTop, nearTop);
        edges[nearArc.Index] = MakeEdge(surface.CreateIsoCurveAtU(0), nearTop, nearFront);
        edges[frontRail.Index] = MakeEdge(surface.CreateIsoCurveAtV(1), nearFront, farFront);
        edges[farArc.Index] = MakeEdge(surface.CreateIsoCurveAtU(1), farTop, farFront);
        var shortened = InnerLPrismEndEdges(near, far);
        if (shortened.Distinct().Count() != 4 ||
            !Clip(near.FirstEdge, nearTop, nearTop) || !Clip(near.SecondEdge, nearTop, nearFront) ||
            !Clip(far.FirstEdge, farFront, farTop) || !Clip(far.SecondEdge, farFront, farFront))
            return false;

        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        loops[top.Loop.Index] = new(ReadRailFace(top, selected));
        loops[front.Loop.Index] = new(ReadRailFace(front, frontRail));
        loops[near.Face.Loop.Index] = new(ReadEnd(near, nearTop, nearArc));
        loops[far.Face.Loop.Index] = new(ReadEnd(far, farFront, farArc));
        var blendLoop = new BrepLoopId(body.Loops.Length);
        loops[blendLoop.Index] = new(new BrepEdgeUse[]
        {
            RoundUse(selected, !startsNear, new(0, 0), new(1, 0)),
            RoundUse(farArc, false, new(1, 0), new(1, 1)),
            RoundUse(frontRail, true, new(1, 1), new(0, 1)),
            RoundUse(nearArc, true, new(0, 1), new(0, 0)),
        });

        var blendFace = new BrepFaceId(body.Faces.Length);
        var shells = body.Shells.ToArray();
        BrepFaceUse? materialSide = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reversed = ReverseBlend(shell, top, selected);
            if (reversed != ReverseBlend(shell, front, frontRail) || reversed != ReverseBlend(shell, near.Face, nearArc) ||
                reversed != ReverseBlend(shell, far.Face, farArc))
                return false;
            var side = new BrepFaceUse(blendFace, reversed);
            if (!body.GetRegion(shell.Region).IsVoid)
                materialSide = side;
            shells[i] = new(shell.Region, [.. shell.Faces, side]);
        }
        if (materialSide is not { } material)
            return false;
        BrepFace[] faces = [.. body.Faces, new(surface, [blendLoop], material.IsReversed, surfaceLabel: label)];
        var regions = body.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, tolerance: body.Tolerance);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [nearTop, nearFront, farTop, farFront], roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, tolerance: body.Tolerance);
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in new[] { selected, nearArc, frontRail, farArc }.Concat(shortened))
            if (candidate.GetRadialEdgeUses(id).Length != 2 || !candidate.TryBoundEdgeTrimGap(id, reach, out _, token))
                return false;
        token.ThrowIfCancellationRequested();
        result = candidate;
        return true;

        bool Clip(BrepEdgeId id, BrepVertexId oldVertex, BrepVertexId newVertex)
        {
            var source = body.GetEdge(id);
            if (source.CurveLabel is not null || source.MassAttribute is not null ||
                source.IsNativeBareLine is true && source.NativeLineBasis is null ||
                !body.TryBoundEdgeTrimGap(id, reach, out _, token) ||
                !TryClipInnerLPrismEdge(source, oldVertex, vertices[newVertex.Index].Point, out var clipped) ||
                clipped.Curve is not BSplineCurve form ||
                !ReadInnerLPrismAffineForm(source.Curve, source.Interval).TryBoundCorrespondenceGap(clipped.Interval,
                    form, clipped.Interval, out var gap, cancellationToken: token) || gap > reach)
                return false;
            edges[id.Index] = source.StartVertex == oldVertex ? clipped with { StartVertex = newVertex } : clipped with { EndVertex = newVertex };
            return true;
        }

        BrepEdgeUse[] ReadRailFace(PlanarTaperFace face, BrepEdgeId rail) => Array.ConvertAll(face.Uses, use =>
            use.Edge != selected ? Held(use) : new(rail, rail == selected ? use.IsReversed : !StartsAt(use, nearTop), Project(rail, face)));

        BrepEdgeUse[] ReadEnd(PlanarTaperCap cap, BrepVertexId corner, BrepEdgeId arc)
        {
            var boundary = new List<BrepEdgeUse>(cap.Face.Uses.Length + 1);
            foreach (var use in cap.Face.Uses)
            {
                boundary.Add(Held(use));
                if ((use.Edge == cap.FirstEdge || use.Edge == cap.SecondEdge) && !StartsAt(use, corner))
                    boundary.Add(new(arc, use.Edge == cap.SecondEdge, Project(arc, cap.Face)));
            }
            return boundary.ToArray();
        }

        BrepEdgeUse Held(BrepEdgeUse use) => shortened.Contains(use.Edge)
            ? use with { ParameterCurve = new BoundedUvCurve(use.ParameterCurve, edges[use.Edge.Index].Interval) } : use;

        bool StartsAt(BrepEdgeUse use, BrepVertexId vertex)
        {
            var edge = body.GetEdge(use.Edge);
            return (use.IsReversed ? edge.EndVertex : edge.StartVertex) == vertex;
        }

        ICurve3d Project(BrepEdgeId id, PlanarTaperFace face)
        {
            var form = (BSplineCurve)edges[id.Index].Curve;
            var controls = new Point2d[form.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var point = face.ParameterPoint(form.ControlPoints[i]);
                controls[i] = new(point.X, point.Y);
            }
            if (form.Weights.IsEmpty)
                return new BSplineCurve2d(form.Degree, controls, form.Knots);
            var weighted = new HomogeneousPoint2d[controls.Length];
            for (var i = 0; i < weighted.Length; i++)
                weighted[i] = new(new Vector2d(controls[i].X * form.Weights[i], controls[i].Y * form.Weights[i]), form.Weights[i]);
            return new HomogeneousBSplineCurve2d(form.Degree, weighted, form.Knots);
        }

        bool ReverseBlend(BrepShell shell, PlanarTaperFace owner, BrepEdgeId id) =>
            shell.Faces.ToArray().Single(use => use.Face == owner.Id).IsReversed ^
            (loops[owner.Loop.Index].Edges.ToArray().Single(use => use.Edge == id).IsReversed ==
             loops[blendLoop.Index].Edges.ToArray().Single(use => use.Edge == id).IsReversed);

        static BrepEdge MakeEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);

        static BrepEdgeUse RoundUse(BrepEdgeId id, bool reverse, Point2d from, Point2d to) =>
            new(id, reverse, new BSplineCurve2d(1, reverse ? [to, from] : [from, to], [0, 0, 1, 1]));
    }

    internal static bool TryCoverTaperedWedgeRoundoff(Brep candidate, ReadOnlySpan<BrepVertexId> generated, double roundoff,
        out BrepVertex[] covered)
    {
        covered = candidate.Vertices.ToArray();
        foreach (var vertex in generated)
        {
            var gap = 0d;
            for (var i = 0; i < candidate.Edges.Length; i++)
            {
                var id = new BrepEdgeId(i);
                var edge = candidate.GetEdge(id);
                var atStart = edge.StartVertex == vertex;
                if (!atStart && edge.EndVertex != vertex)
                    continue;
                foreach (var use in candidate.GetRadialEdgeUses(id))
                {
                    if (candidate.GetEdgeUseVertexGap(use, atEnd: atStart == use.IsUpper) is not { FaceFoot: { } foot } sample ||
                        sample.Vertex != vertex ||
                        !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, sample.EdgePoint, out var edgeGap) ||
                        !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, foot.Point, out var faceGap))
                        return false;
                    var face = candidate.GetFace(use.Face);
                    var trim = candidate.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                    var uv = trim.Evaluate(sample.EdgeParameter, atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
                    var onFace = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
                    if (!CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, onFace, out var heldGap))
                        return false;
                    gap = Math.Max(gap, Math.Max(heldGap, Math.Max(Math.Max(edgeGap, sample.EdgeDistance), Math.Max(faceGap, foot.Distance))));
                }
            }
            if (!(gap <= roundoff))
                return false;
            covered[vertex.Index] = covered[vertex.Index] with { Tolerance = gap == 0 ? 0 : Math.BitIncrement(2 * gap) };
        }
        return true;
    }
}
