// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the plane through a held crease in blend/fillet_corner/topology/end_smooth.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundPlanarCreaseEnd(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (7, 15, 10) ||
            !(selection.Radius > tolerance) || !double.IsFinite(selection.Radius))
            return false;
        try
        {
            if (!TryPrepareCreaseEndRound(body, selection, tolerance, cancellationToken, out var round) ||
                !TryAssembleCreaseEndRound(body, selection.Edge, round, tolerance, cancellationToken, out var result))
                return false;
            rounded = result;
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryPrepareCreaseEndRound(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out CreaseEndRound? round)
    {
        round = null;
        var guide = body.GetEdge(selection.Edge);
        if (guide is not { CurveLabel: null, MassAttribute: null, RayTraversalIsReversed: false } ||
            guide.StartVertex is not { } start || guide.EndVertex is not { } end ||
            body.GetVertex(start).MassAttribute is not null || body.GetVertex(end).MassAttribute is not null ||
            body.GetRadialEdgeUses(selection.Edge) is not [var left, var right] || left.Face == right.Face ||
            !TryReadTaperFaces(body, tolerance, out var faces) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;

        var first = faces[left.Face.Index];
        var second = faces[right.Face.Index];
        if (TryEnd(start, end, first, second, out round) || TryEnd(start, end, second, first, out round) ||
            TryEnd(end, start, first, second, out round) || TryEnd(end, start, second, first, out round))
            return true;
        return false;

        bool TryEnd(BrepVertexId nearVertex, BrepVertexId farVertex, PlanarTaperFace bottom, PlanarTaperFace side,
            [NotNullWhen(true)] out CreaseEndRound? prepared)
        {
            prepared = null;
            cancellationToken.ThrowIfCancellationRequested();
            var origin = body.GetVertex(nearVertex).Point;
            var finish = body.GetVertex(farVertex).Point;
            var cosLimit = Math.Cos(Math.PI / 18);
            if (!finish.OffsetFrom(origin).TryNormalizeDirection(out var axis) ||
                !TryReadPlanarRoundCap(body, faces, bottom, side, selection.Edge, nearVertex, out var near) ||
                !TryReadPlanarRoundCap(body, faces, bottom, side, selection.Edge, farVertex, out var far) ||
                near.Face.Id == far.Face.Id || bottom.Uses.Length != 4 || side.Uses.Length != 5 ||
                near.Face.Uses.Length != 4 || far.Face.Uses.Length != 4 ||
                !near.FirstEnd.OffsetFrom(origin).TryNormalizeDirection(out var crease) ||
                !near.SecondEnd.OffsetFrom(origin).TryNormalizeDirection(out var runOn) ||
                -axis.Dot(runOn) < cosLimit || Math.Abs(axis.Dot(crease)) > Math.Sin(Math.PI / 18) ||
                -axis.Dot(far.Face.Inward) < cosLimit ||
                ReadOpenRoundSide(bottom, side, far.FirstEnd, far.SecondEnd, finish) != 1)
                return false;
            var fold = bottom.Inward.Dot(near.Face.Inward);
            if (!(fold > cosLimit && fold < Math.Cos(Math.PI / 180)))
                return false;
            foreach (var planar in faces)
                if (body.GetFace(planar.Id) is not { Plane: not null, SurfaceLabel: null, MassAttribute: null,
                        ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null })
                    return false;
            if (!axis.Subtract(crease.Scale(axis.Dot(crease))).TryNormalizeDirection(out var normal) ||
                !TryBuildStraightBlendSection(bottom, side, origin, finish, axis, 1, selection.Radius, false, tolerance,
                    out var section, out var label) || label is null)
                return false;

            // The unshifted square cut runs the first rail through the crease. The
            // drafted side keeps the other rail past the original sharp continuation.
            if (!(section.ControlPoints[0].OffsetFrom(origin).Dot(normal) < -8 * tolerance))
                return false;
            var start = CutCreaseRoundPlane(section, axis, origin, normal);
            var end = CutOpenRoundEnd(section, axis, far, finish);
            var a = start.ControlPoints[0];
            var b = start.ControlPoints[^1];
            if (!IsOnSegment(a, origin, near.FirstEnd, tolerance) ||
                !(a.OffsetFrom(origin).Length > 8 * tolerance && near.FirstEnd.OffsetFrom(a).Length > 8 * tolerance) ||
                body.ClassifyFaceUv(side.Id, side.Chart.ParametersOf(b), tolerance).Location != BrepFacePointLocation.Interior ||
                !(b.OffsetFrom(origin).Dot(axis) < -8 * tolerance) ||
                !FitsOpenRoundEnd(body, far, finish, end, BrepFacePointLocation.Interior, tolerance))
                return false;

            // Both bounded oblique sections keep the same rational meridian clock.
            // Every axial interval is positive, and each input plane supports all
            // stock vertices and replacement controls on its material side.
            if (section.Weights.IsEmpty)
                return false;
            for (var i = 0; i < section.ControlPoints.Length; i++)
                if (!(section.Weights[i] > 0 && end.ControlPoints[i].OffsetFrom(start.ControlPoints[i]).Dot(axis) > tolerance))
                    return false;
            var surface = new BSplineSurface(1, section.Degree, [.. start.ControlPoints, .. end.ControlPoints],
                [0, 0, 1, 1], section.Knots, [.. section.Weights, .. section.Weights]);
            foreach (var planar in faces)
            {
                var planePoint = new RoundedVector3d(planar.Corners[0]);
                var inward = new RoundedVector3d(planar.Inward);
                foreach (var vertex in body.Vertices)
                    if (!InHalfSpace(vertex.Point))
                        return false;
                foreach (var point in surface.ControlPoints)
                    if (!InHalfSpace(point))
                        return false;

                bool InHalfSpace(Point3d point) => (new RoundedVector3d(point) - planePoint).Dot(inward).Low >= -tolerance;
            }
            if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
                !FitsOpenRail(body, bottom, surface.CreateIsoCurveAtV(surface.DomainV.Start), near.FirstEdge, far.FirstEdge, tolerance) ||
                !FitsOpenRail(body, side, surface.CreateIsoCurveAtV(surface.DomainV.End), near.SecondEdge, far.SecondEdge, tolerance))
                return false;
            // These three carriers are restricted in place. The straight guide has
            // already qualified from the stock faces and is replaced by a new rail.
            // The short continuation keeps its original carrier and both trims.
            foreach (var id in new[] { near.FirstEdge, far.FirstEdge, far.SecondEdge })
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = body.GetEdge(id);
                if (edge.CurveLabel is not null || edge.MassAttribute is not null ||
                    edge.IsNativeBareLine is true && edge.NativeLineBasis is null ||
                    !body.TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken))
                    return false;
            }

            if (!a.OffsetFrom(origin).TryNormalizeDirection(out var u) || !normal.Cross(u).TryNormalizeDirection(out var v))
                return false;
            if (b.OffsetFrom(origin).Dot(v) < 0)
                v = v.Scale(-1);
            var cap = new PlanarSurface3d(origin, u, v);
            prepared = new(nearVertex, farVertex, bottom, side, near, far, start, end, surface, label, cap);
            return true;
        }
    }

    private static BSplineCurve CutCreaseRoundPlane(BSplineCurve circle, Vector3d axis, Point3d origin, Vector3d normal)
    {
        var cosine = axis.Dot(normal);
        var controls = circle.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
            controls[i] = controls[i].Along(axis, origin.OffsetFrom(controls[i]).Dot(normal) / cosine);
        return new(circle.Degree, controls, circle.Knots, circle.Weights);
    }

    private static bool TryAssembleCreaseEndRound(Brep body, BrepEdgeId guideId, CreaseEndRound round,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var vertexCount = body.Vertices.Length;
        var edgeCount = body.Edges.Length;
        var near = round.NearVertex;
        var far = round.FarVertex;
        var nearBottom = new BrepVertexId(vertexCount);
        var nearSide = new BrepVertexId(vertexCount + 1);
        var farSide = new BrepVertexId(vertexCount + 2);
        var railSide = new BrepEdgeId(edgeCount);
        var nearArc = new BrepEdgeId(edgeCount + 1);
        var farArc = new BrepEdgeId(edgeCount + 2);
        var creasePiece = new BrepEdgeId(edgeCount + 3);
        var sideLink = new BrepEdgeId(edgeCount + 4);
        var roundId = new BrepFaceId(body.Faces.Length);
        var capId = new BrepFaceId(roundId.Index + 1);
        var roundLoop = new BrepLoopId(body.Loops.Length);
        var capLoop = new BrepLoopId(roundLoop.Index + 1);
        var bounds = round.Surface.ActiveSurfaceBounds;
        var guide = body.GetEdge(guideId);
        var guideStartsNear = guide.StartVertex == near;
        var origin = body.GetVertex(near).Point;
        BrepVertex[] vertices = [.. body.Vertices, new(round.NearCut.ControlPoints[0]), new(round.NearCut.ControlPoints[^1]),
            new(round.FarCut.ControlPoints[^1])];
        vertices[far.Index] = new(round.FarCut.ControlPoints[0]);

        var edges = new BrepEdge[edgeCount + 5];
        body.Edges.CopyTo(edges);
        var bottomCurve = round.Surface.CreateIsoCurveAtV(bounds.V.Min);
        edges[guideId.Index] = guideStartsNear ? MakeEdge(bottomCurve, nearBottom, far) : MakeEdge(bottomCurve.Reverse(), far, nearBottom);
        edges[railSide.Index] = MakeEdge(round.Surface.CreateIsoCurveAtV(bounds.V.Max), nearSide, farSide);
        edges[nearArc.Index] = MakeEdge(round.NearCut, nearBottom, nearSide);
        edges[farArc.Index] = MakeEdge(round.FarCut, far, farSide);
        edges[sideLink.Index] = MakeEdge(new LineSegment3d(origin, vertices[nearSide.Index].Point).ToBSplineCurve(), near, nearSide);
        var crease = body.GetEdge(round.Near.FirstEdge);
        var creaseStartsNear = crease.StartVertex == near;
        if ((creaseStartsNear ? crease.EndVertex : crease.StartVertex) is not { } oppositeCreaseVertex ||
            !Clip(round.Near.FirstEdge, near, nearBottom) || !Clip(round.Far.FirstEdge, far, far) ||
            !Clip(round.Far.SecondEdge, far, farSide) ||
            !TryClipInnerLPrismEdge(crease, oppositeCreaseVertex, vertices[nearBottom.Index].Point, out var piece))
            return false;
        edges[creasePiece.Index] = creaseStartsNear ? piece with { EndVertex = nearBottom } : piece with { StartVertex = nearBottom };

        var loops = new BrepLoop[body.Loops.Length + 2];
        body.Loops.CopyTo(loops);
        loops[round.Bottom.Loop.Index] = new(ReadBottom());
        loops[round.Side.Loop.Index] = new(ReadSide());
        loops[round.Near.Face.Loop.Index] = new(ReadNearStock());
        loops[round.Far.Face.Loop.Index] = new(ReadFar());
        loops[roundLoop.Index] = new(new BrepEdgeUse[]
        {
            RoundUse(guideId, !guideStartsNear, new(bounds.U.Min, bounds.V.Min), new(bounds.U.Max, bounds.V.Min)),
            RoundUse(farArc, false, new(bounds.U.Max, bounds.V.Min), new(bounds.U.Max, bounds.V.Max)),
            RoundUse(railSide, true, new(bounds.U.Max, bounds.V.Max), new(bounds.U.Min, bounds.V.Max)),
            RoundUse(nearArc, true, new(bounds.U.Min, bounds.V.Max), new(bounds.U.Min, bounds.V.Min)),
        });
        loops[capLoop.Index] = new(new BrepEdgeUse[]
        {
            new(creasePiece, !creaseStartsNear, Project(creasePiece, round.Cap.GetParameters)),
            new(nearArc, false, Project(nearArc, round.Cap.GetParameters)),
            new(sideLink, true, Project(sideLink, round.Cap.GetParameters)),
        });

        var capDomain = Bounds2d.Empty;
        foreach (var point in round.NearCut.ControlPoints)
            capDomain = capDomain.Include(round.Cap.GetParameters(point));
        capDomain = capDomain.Include(round.Cap.GetParameters(origin)).Expand(8 * tolerance);
        var shells = body.Shells.ToArray();
        BrepFaceUse? materialRound = null, materialCap = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var cylinderSide = new BrepFaceUse(roundId, OppositeSide(shell, round.Bottom, guideId, roundLoop));
            var planarSide = new BrepFaceUse(capId, OppositeSide(shell, round.Side, sideLink, capLoop));
            if (cylinderSide.IsReversed != OppositeSide(shell, round.Side, railSide, roundLoop) ||
                cylinderSide.IsReversed != OppositeSide(shell, round.Far.Face, farArc, roundLoop) ||
                planarSide.IsReversed != OppositeSide(shell, round.Near.Face, creasePiece, capLoop) ||
                Direction(cylinderSide.IsReversed, roundLoop, nearArc) == Direction(planarSide.IsReversed, capLoop, nearArc))
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                (materialRound, materialCap) = (cylinderSide, planarSide);
            shells[i] = new(shell.Region, [.. shell.Faces, cylinderSide, planarSide]);
        }
        if (materialRound is not { } heldRound || materialCap is not { } heldCap)
            return false;
        BrepFace[] faces = [.. body.Faces, new(round.Surface, [roundLoop], heldRound.IsReversed, surfaceLabel: round.Label),
            new(round.Cap, capDomain, [capLoop], heldCap.IsReversed)];

        foreach (var id in new[] { nearBottom, nearSide, far, farSide })
            if (!MeasureVertex(id, faces))
                return false;
        var candidate = new Brep(vertices, edges, loops, faces, shells, body.Regions.ToArray(), tolerance: body.Tolerance);
        if (!candidate.IsManifoldSolid || !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        foreach (var id in new[] { guideId, round.Near.FirstEdge, round.Far.FirstEdge, round.Far.SecondEdge,
                     railSide, nearArc, farArc, creasePiece, sideLink })
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!candidate.TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken))
                return false;
        }
        result = candidate;
        return true;

        bool Clip(BrepEdgeId id, BrepVertexId old, BrepVertexId to)
        {
            var source = body.GetEdge(id);
            if (!TryClipInnerLPrismEdge(source, old, vertices[to.Index].Point, out var clipped))
                return false;
            edges[id.Index] = source.StartVertex == old ? clipped with { StartVertex = to } : clipped with { EndVertex = to };
            return true;
        }

        BrepEdgeUse[] ReadBottom() => Array.ConvertAll(body.GetLoop(round.Bottom.Loop).Edges.ToArray(), use =>
            use.Edge == guideId ? use with { ParameterCurve = ProjectStock(guideId, round.Bottom) } :
            use.Edge == round.Near.FirstEdge || use.Edge == round.Far.FirstEdge ? Held(use, use.Edge) : use);

        BrepEdgeUse[] ReadSide()
        {
            var uses = new List<BrepEdgeUse>();
            foreach (var use in body.GetLoop(round.Side.Loop).Edges)
            {
                if (use.Edge != guideId)
                {
                    uses.Add(use.Edge == round.Far.SecondEdge ? Held(use, use.Edge) : use);
                    continue;
                }
                var fromNear = TraversalStartsAt(use, near);
                var link = new BrepEdgeUse(sideLink, !fromNear, ProjectStock(sideLink, round.Side));
                if (fromNear)
                    uses.Add(link);
                uses.Add(new(railSide, !fromNear, ProjectStock(railSide, round.Side)));
                if (!fromNear)
                    uses.Add(link);
            }
            return uses.ToArray();
        }

        BrepEdgeUse[] ReadNearStock()
        {
            var uses = new List<BrepEdgeUse>();
            foreach (var use in body.GetLoop(round.Near.Face.Loop).Edges)
            {
                if (use.Edge != round.Near.FirstEdge)
                {
                    uses.Add(use);
                    continue;
                }
                var fromNear = TraversalStartsAt(use, near);
                if (fromNear)
                    uses.Add(Held(use, creasePiece));
                uses.Add(Held(use, use.Edge));
                if (!fromNear)
                    uses.Add(Held(use, creasePiece));
            }
            return uses.ToArray();
        }

        BrepEdgeUse[] ReadFar()
        {
            var uses = new List<BrepEdgeUse>();
            foreach (var use in body.GetLoop(round.Far.Face.Loop).Edges)
            {
                if (use.Edge != round.Far.FirstEdge && use.Edge != round.Far.SecondEdge)
                {
                    uses.Add(use);
                    continue;
                }
                uses.Add(Held(use, use.Edge));
                if (!TraversalStartsAt(use, far))
                    uses.Add(new(farArc, use.Edge == round.Far.SecondEdge, ProjectStock(farArc, round.Far.Face)));
            }
            return uses.ToArray();
        }

        bool TraversalStartsAt(BrepEdgeUse use, BrepVertexId vertex)
        {
            var edge = body.GetEdge(use.Edge);
            return (use.IsReversed ? edge.EndVertex : edge.StartVertex) == vertex;
        }

        BrepEdgeUse Held(BrepEdgeUse use, BrepEdgeId id) =>
            new(id, use.IsReversed, new BoundedUvCurve(use.ParameterCurve, edges[id.Index].Interval));

        ICurve3d ProjectStock(BrepEdgeId id, PlanarTaperFace owner) =>
            Project(id, point => new Bounds2d(owner.Chart.U, owner.Chart.V).Clamp(owner.Chart.ParametersOf(point)));

        ICurve3d Project(BrepEdgeId id, Func<Point3d, Point2d> parameters)
        {
            var curve = (BSplineCurve)edges[id.Index].Curve;
            var uv = Array.ConvertAll(curve.ControlPoints.ToArray(), point => parameters(point));
            if (curve.Weights.IsEmpty)
                return new BSplineCurve2d(curve.Degree, uv, curve.Knots);
            var controls = new HomogeneousPoint2d[uv.Length];
            for (var i = 0; i < uv.Length; i++)
            {
                var weight = curve.Weights[i];
                controls[i] = new(new Vector2d(uv[i].X * weight, uv[i].Y * weight), weight);
            }
            return new HomogeneousBSplineCurve2d(curve.Degree, controls, curve.Knots);
        }

        BrepEdgeUse RoundUse(BrepEdgeId id, bool reversed, Point2d from, Point2d to)
        {
            var range = edges[id.Index].Interval;
            Point2d[] controls = reversed ? [to, from] : [from, to];
            return new(id, reversed, new BSplineCurve2d(1, controls, [range.Min, range.Min, range.Max, range.Max]));
        }

        bool OppositeSide(BrepShell shell, PlanarTaperFace owner, BrepEdgeId edge, BrepLoopId loop)
        {
            var side = shell.Faces.ToArray().Single(use => use.Face == owner.Id);
            return Direction(side.IsReversed, owner.Loop, edge) == Direction(false, loop, edge);
        }

        bool Direction(bool reversed, BrepLoopId loop, BrepEdgeId edge) =>
            reversed ^ loops[loop.Index].Edges.ToArray().Single(use => use.Edge == edge).IsReversed;

        bool MeasureVertex(BrepVertexId id, BrepFace[] owners)
        {
            var vertex = vertices[id.Index];
            var center = new RoundedVector3d(vertex.Point);
            var gap = 0d;
            foreach (var owner in owners)
                foreach (var loop in owner.Loops)
                    foreach (var use in loops[loop.Index].Edges)
                    {
                        var edge = edges[use.Edge.Index];
                        var atStart = edge.StartVertex == id;
                        if (!atStart && edge.EndVertex != id)
                            continue;
                        var parameter = atStart ? edge.Interval.Min : edge.Interval.Max;
                        var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
                        var uv = use.ParameterCurve.Evaluate(parameter, side);
                        var held = owner.Surface.ActiveSurfaceBounds.Clamp(new Point2d(uv.X, uv.Y));
                        var lift = owner.Surface.Evaluate(held.X, held.Y);
                        var end = edge.Curve.Evaluate(parameter, side);
                        gap = Math.Max(gap, Math.Max((center - new RoundedVector3d(lift)).Length().High,
                            (center - new RoundedVector3d(end)).Length().High));
                        // Full validation also measures the closest point on the held analytic plane.
                        if (owner.Plane is { } plane)
                        {
                            if (!plane.TryDropPoint(vertex.Point, out var foot, owner.Surface.ActiveSurfaceBounds))
                                return false;
                            gap = Math.Max(gap, Math.Max(foot.Distance, (center - new RoundedVector3d(foot.Point)).Length().High));
                        }
                    }
            if (!(gap <= tolerance / 2))
                return false;
            vertices[id.Index] = vertex with { Tolerance = gap > 0 ? Math.BitIncrement(2 * gap) : 0 };
            return true;
        }

        static BrepEdge MakeEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);
    }

    private sealed record CreaseEndRound(BrepVertexId NearVertex, BrepVertexId FarVertex, PlanarTaperFace Bottom,
        PlanarTaperFace Side, PlanarTaperCap Near, PlanarTaperCap Far, BSplineCurve NearCut, BSplineCurve FarCut,
        BSplineSurface Surface, CylinderFaceLabel Label, PlanarSurface3d Cap);
}
