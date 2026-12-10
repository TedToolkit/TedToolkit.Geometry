// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Uses the separated low terminal's two axial support ribs in SolidCore #20421.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryAssembleSeparatedBossRootPair(Brep body, SeparatedBossRootPlan plan, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var low = plan.Low;
        var high = plan.High;
        var split = plan.Split;
        var vertices = body.Vertices.ToArray().ToList();
        var edges = body.Edges.ToArray().ToList();
        var faces = body.Faces.ToArray().ToList();
        var loops = body.Loops.ToArray().ToList();
        if (new[] { plan.Start, plan.Joint, plan.End, split.Bend }.Distinct().Count() != 4 ||
            new[] { plan.Start, plan.Joint, plan.End, split.Bend }.Any(id => vertices[id.Index].MassAttribute is not null) ||
            new[] { plan.Wall, plan.Floor, low.Site.Id, split.Outer, high.Site.Id }.Distinct().Count() != 5)
            return false;

        var lowDomain = low.Chart.ModeledDomain;
        var highDomain = high.Chart.ModeledDomain;
        if (lowDomain.V != highDomain.V)
            return false;
        var meridian = split.Meridian;
        var p = meridian.Curve.ControlPoints[0];
        var s = meridian.Curve.ControlPoints[^1];
        if (s != split.OuterRib.Curve.ControlPoints[0] ||
            !SeparatedNear(p, low.WallRail.ControlPoints[0], tolerance / 8) ||
            !SeparatedNear(high.Terminal.Curve.ControlPoints[0], high.WallRail.ControlPoints[^1], tolerance / 8))
            return false;

        Move(plan.Start, p);
        Move(split.Bend, s);
        Move(plan.Joint, low.Joint.ControlPoints[0]);
        Move(plan.End, high.WallRail.ControlPoints[^1]);
        var q = AppendVertex(split.OuterRib.Curve.ControlPoints[^1]);
        var jointFloor = AppendVertex(low.Joint.ControlPoints[^1]);
        var highFloor = AppendVertex(high.FloorRail.ControlPoints[^1]);

        var lowFloorRail = AppendEdge(low.FloorRail, q, jointFloor);
        var highFloorRail = AppendEdge(high.FloorRail, jointFloor, highFloor);
        var commonRib = AppendEdge(low.Joint, plan.Joint, jointFloor);
        var outerRib = AppendEdge(split.OuterRib.Curve, split.Bend, q);
        var highRib = AppendEdge(high.Terminal.Curve, plan.End, highFloor);
        // Reuse the table slot of the removed short platform edge. Its old geometry and
        // radial order are replaced by the new meridian; no source edge identity is carried.
        var meridianId = low.Site.Second;
        edges[meridianId.Index] = NewEdge(meridian.Curve, plan.Start, split.Bend, tolerance);
        edges[low.Guide.Index] = NewEdge(low.WallRail, plan.Start, plan.Joint, body.GetEdge(low.Guide).Tolerance);
        edges[high.Guide.Index] = NewEdge(high.WallRail, plan.Joint, plan.End, body.GetEdge(high.Guide).Tolerance);

        var rulings = new[] { low.Site.First, split.Ruling, plan.OldSeam, high.Site.First };
        if (rulings.Concat([split.FloorEdge, high.Site.Second, meridianId, low.Guide, high.Guide]).Distinct().Count() != 9)
            return false;
        foreach (var id in rulings)
            if (!UpdateRuling(id))
                return false;
        if (!CoverBendRulingRoundoff() ||
            !ShortenFloor(split.FloorEdge, split.Bend, q) || !ShortenFloor(high.Site.Second, plan.End, highFloor))
            return false;

        // Rewrite each affected loop in the old face's authored direction. The two
        // bridge uses are inserted only at the original incident carrier pair.
        var oldSlots = new Dictionary<BrepLoopId, int[]>();
        if (!Rewrite(plan.Wall) || !Rewrite(plan.Floor) || !Rewrite(low.Site.Id) ||
            !Rewrite(split.Outer) || !Rewrite(high.Site.Id))
            return false;

        BrepFaceId lowFace = new(faces.Count), highFace = new(faces.Count + 1);
        BrepLoopId lowLoop = new(loops.Count);
        loops.Add(new BrepLoop(new BrepEdgeUse[]
        {
            new(low.Guide, false, Horizontal(low.WallRail, lowDomain.V.Min)),
            new(commonRib, false, Vertical(low.Joint, lowDomain.U.Max)),
            new(lowFloorRail, true, Horizontal(low.FloorRail, lowDomain.V.Max)),
            new(outerRib, true, split.OuterRib.TorusParameters),
            new(meridianId, true, meridian.TorusParameters),
        }));
        BrepLoopId highLoop = new(loops.Count);
        loops.Add(new BrepLoop(new BrepEdgeUse[]
        {
            new(high.Guide, false, Horizontal(high.WallRail, highDomain.V.Min)),
            new(highRib, false, high.Terminal.TorusParameters),
            new(highFloorRail, true, Horizontal(high.FloorRail, highDomain.V.Max)),
            new(commonRib, true, Vertical(high.Joint, highDomain.U.Min)),
        }));

        var shells = body.Shells.ToArray();
        bool? materialDirection = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            if (shell.Vertex is not null || !shell.WireEdges.IsEmpty || shell.Faces.Length != body.Faces.Length)
                return false;
            var reverse = !Direction(shell, plan.Wall, low.Guide);
            if (Direction(shell, plan.Wall, high.Guide) == reverse ||
                Direction(shell, plan.Floor, lowFloorRail) != reverse ||
                Direction(shell, plan.Floor, highFloorRail) != reverse ||
                Direction(shell, low.Site.Id, meridianId) != reverse ||
                Direction(shell, split.Outer, outerRib) != reverse ||
                Direction(shell, high.Site.Id, highRib) == reverse)
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                materialDirection = reverse;
            shells[i] = new(shell.Region, [.. shell.Faces, new(lowFace, reverse), new(highFace, reverse)]);
        }
        if (materialDirection is not { } front)
            return false;
        faces.Add(new(low.Chart.Spline, [lowLoop], front, modeledDomain: lowDomain, surfaceLabel: low.Label));
        faces.Add(new(high.Chart.Spline, [highLoop], front, modeledDomain: highDomain, surfaceLabel: high.Label));

        var radials = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            if (i == low.Guide.Index || i == high.Guide.Index || i == meridianId.Index ||
                body.GetAuthoredRadialUses(i) is not { } cycle)
                continue;
            var mapped = new BrepEdgeUseReference[cycle.Length];
            for (var k = 0; k < cycle.Length; k++)
            {
                var use = cycle[k];
                var loop = body.GetFace(use.Face).Loops[use.LoopIndex];
                if (oldSlots.TryGetValue(loop, out var positions))
                {
                    var at = positions[use.TrimIndex];
                    if (at < 0)
                        return false;
                    use = use with { TrimIndex = at };
                }
                mapped[k] = use;
            }
            radials[i] = mapped;
        }

        var candidate = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
            body.Regions.ToArray(), radials, tolerance: body.Tolerance).ReanchorAuthoredRadialUses(cancellationToken);
        if ((candidate.Faces.Length, candidate.Edges.Length, candidate.Vertices.Length) != (10, 24, 16) ||
            !candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0))
            return false;
        foreach (var id in rulings.Concat([split.FloorEdge, high.Site.Second, lowFloorRail, highFloorRail, commonRib]))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!candidate.TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken))
                return false;
        }
        if (!ProveGuide(low, lowFace) || !ProveGuide(high, highFace) ||
            !ProveRib(meridianId, lowFace, low.Site.Id, meridian) ||
            !ProveRib(outerRib, lowFace, split.Outer, split.OuterRib) ||
            !ProveRib(highRib, highFace, high.Site.Id, high.Terminal) ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;
        result = candidate;
        return true;

        void Move(BrepVertexId id, Point3d point)
        {
            if (vertices[id.Index].MassAttribute is not null)
                throw new NotSupportedException("A separated round cannot move a vertex carrying a mass attribute.");
            vertices[id.Index] = vertices[id.Index] with { Point = point };
        }

        BrepVertexId AppendVertex(Point3d point)
        {
            BrepVertexId id = new(vertices.Count);
            vertices.Add(new(point) { Tolerance = tolerance });
            return id;
        }

        BrepEdgeId AppendEdge(BSplineCurve curve, BrepVertexId from, BrepVertexId to)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(NewEdge(curve, from, to, tolerance));
            return id;
        }

        bool UpdateRuling(BrepEdgeId id)
        {
            var source = body.GetEdge(id);
            if (source.MassAttribute is not null || source.StartVertex is not { } a || source.EndVertex is not { } b ||
                !TryRetainBossRootLineClock(source, a, b, vertices, tolerance, cancellationToken, out var updated))
                return false;
            var (shorter, longer) = id == plan.OldSeam ? (updated.Interval, source.Interval) : (source.Interval, updated.Interval);
            if (!(shorter.Length < longer.Length) || !longer.Contains(shorter.Min) || !longer.Contains(shorter.Max))
                return false;
            if (!source.Curve.TryBoundCorrespondenceGap(shorter, updated.Curve, shorter, out var gap, cancellationToken: cancellationToken) ||
                !(gap <= tolerance / 4))
                return false;
            edges[id.Index] = updated;
            return true;
        }

        bool CoverBendRulingRoundoff()
        {
            var original = body.GetEdge(split.Ruling);
            var ruling = edges[split.Ruling.Index];
            var vertex = vertices[split.Bend.Index];
            var atStart = ruling.StartVertex == split.Bend;
            if (!atStart && ruling.EndVertex != split.Bend)
                return false;
            var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
            var point = ruling.Curve.Evaluate(atStart ? ruling.Interval.Min : ruling.Interval.Max, side);
            var measured = point.OffsetFrom(vertex.Point).Length;
            var effectiveVertexZone = vertex.Tolerance > 0 ? vertex.Tolerance : body.Tolerance;
            if (measured <= ruling.Tolerance + vertex.Tolerance && measured <= effectiveVertexZone / 2)
                return true;

            // Cover only the represented debit at the moved common rib endpoint.
            // The continued axial ruling retains the exact original affine carrier and clock.
            var carrier = original.NativeLineBasis ?? (original.Curve is LineSegment3d line ? line : (LineSegment3d?)null);
            if (carrier is not { } basis || ruling.NativeLineBasis != basis ||
                original.Curve.Evaluate(atStart ? original.Interval.Min : original.Interval.Max, side) != body.GetVertex(split.Bend).Point ||
                !CurveGapQueries.TryBoundPointDistance(point, vertex.Point, out var gap))
                return false;
            var span = (new RoundedVector3d(basis.End) - new RoundedVector3d(basis.Start)).ScaledLength().Low;
            var scale = Math.Min(span, Math.Max(point.MaximumMagnitude, vertex.Point.MaximumMagnitude));
            var roundoff = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(16)).Low;
            var diameter = ((RoundedInterval)gap).TightMultiply(2).High;
            if (!(gap <= roundoff && diameter <= Math.Min(body.Tolerance, tolerance / 64)))
                return false;
            vertices[split.Bend.Index] = vertex with { Tolerance = Math.Max(vertex.Tolerance, diameter) };
            return true;
        }

        bool ShortenFloor(BrepEdgeId id, BrepVertexId from, BrepVertexId to)
        {
            var edge = body.GetEdge(id);
            if (edge.MassAttribute is not null || !ReadSeparatedFloorClock(body, id, from, vertices[to.Index].Point, tolerance, out var clock))
                return false;
            edges[id.Index] = edge.StartVertex == from
                ? edge with { StartVertex = to, Interval = new(clock, edge.Interval.Max) }
                : edge with { EndVertex = to, Interval = new(edge.Interval.Min, clock) };
            return true;
        }

        bool Rewrite(BrepFaceId id)
        {
            var face = faces[id.Index];
            if (face.Loops is not [var loopId])
                return false;
            var original = body.GetLoop(loopId);
            var trims = new List<BrepTrim>(original.TrimCount + 1);
            var slots = Enumerable.Repeat(-1, original.TrimCount).ToArray();
            for (var i = 0; i < original.TrimCount; i++)
            {
                var trim = original.GetTrim(i);
                if (trim.Edge is not { } edgeId)
                    return false;
                if (id == plan.Floor && edgeId == meridianId)
                    continue;
                slots[i] = trims.Count;
                if (id == low.Site.Id && edgeId == meridianId)
                {
                    var source = body.GetEdge(edgeId);
                    var directedStart = trim.IsReversed ? source.EndVertex : source.StartVertex;
                    if (directedStart != plan.Start && directedStart != split.Bend)
                        return false;
                    trims.Add(new(meridianId, null, directedStart == split.Bend, meridian.PlaneParameters));
                }
                else if (edgeId == low.Guide || edgeId == high.Guide)
                {
                    var piece = edgeId == low.Guide ? low : high;
                    if (id == plan.Wall)
                        trims.Add(trim with { ParameterCurve = piece.WallTrim });
                    else if (id == plan.Floor)
                    {
                        var rail = edgeId == low.Guide ? lowFloorRail : highFloorRail;
                        trims.Add(trim with { Edge = rail, ParameterCurve = ProjectPlane(face, edges[rail.Index]) });
                    }
                    else
                        return false;
                }
                else if (rulings.Contains(edgeId) || edgeId == split.FloorEdge || edgeId == high.Site.Second)
                {
                    var edge = edges[edgeId.Index];
                    var uv = id == plan.Wall
                        ? ProjectRuling(face, body.GetEdge(edgeId), edge, trim.ParameterCurve, plan.Start, null)
                        : ProjectPlane(face, edge);
                    if (uv is null)
                        return false;
                    trims.Add(trim with { ParameterCurve = uv });
                }
                else
                    trims.Add(trim);
            }

            if (id == split.Outer && !Bridge(trims, slots, split.Ruling, split.FloorEdge, outerRib, split.OuterRib.PlaneParameters) ||
                id == high.Site.Id && !Bridge(trims, slots, high.Site.First, high.Site.Second, highRib, high.Terminal.PlaneParameters))
                return false;
            if (!Closes(trims))
                return false;
            if (id != plan.Wall && !ExtendPlanarChart(id, trims))
                return false;
            oldSlots.Add(loopId, slots);
            loops[loopId.Index] = new(trims.ToArray());
            return true;
        }

        bool Bridge(List<BrepTrim> trims, int[] slots, BrepEdgeId a, BrepEdgeId b, BrepEdgeId join, BSplineCurve uv)
        {
            var positions = Enumerable.Range(0, trims.Count).Where(i =>
            {
                var previous = trims[i].Edge;
                var next = trims[(i + 1) % trims.Count].Edge;
                return previous == a && next == b || previous == b && next == a;
            }).ToArray();
            if (positions is not [var slot])
                return false;
            var start = ReadEnd(trims[slot], atEnd: true);
            var end = ReadEnd(trims[(slot + 1) % trims.Count], atEnd: false);
            var edge = edges[join.Index];
            if (!((edge.StartVertex == start && edge.EndVertex == end) ||
                (edge.EndVertex == start && edge.StartVertex == end)))
                return false;
            var at = slot + 1;
            trims.Insert(at, new(join, null, edge.EndVertex == start, uv));
            for (var i = 0; i < slots.Length; i++)
                if (slots[i] >= at)
                    slots[i]++;
            return true;
        }

        bool ExtendPlanarChart(BrepFaceId id, List<BrepTrim> trims)
        {
            var face = faces[id.Index];
            if (face.Plane is not { } plane || face.ModeledDomain is not { } originalDomain)
                return false;
            var domain = originalDomain;
            foreach (var trim in trims)
            {
                if (trim.Edge is not { } edgeId)
                    return false;
                var edge = edges[edgeId.Index];
                var curve = BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval);
                if (curve is null)
                    return false;
                foreach (var point in curve.ControlPoints)
                    domain = domain.Include(new Point2d(point.X, point.Y));
            }
            if (domain != originalDomain)
                faces[id.Index] = new BrepFace(plane, domain, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute)
                    .WithTolerance(face.Tolerance);
            return true;
        }

        bool Closes(List<BrepTrim> trims) => trims.Count > 0 && Enumerable.Range(0, trims.Count)
            .All(i => ReadEnd(trims[i], atEnd: true) == ReadEnd(trims[(i + 1) % trims.Count], atEnd: false));

        BrepVertexId? ReadEnd(BrepTrim trim, bool atEnd)
        {
            var edge = edges[trim.Edge!.Value.Index];
            return atEnd != trim.IsReversed ? edge.EndVertex : edge.StartVertex;
        }

        bool Direction(BrepShell shell, BrepFaceId face, BrepEdgeId edge)
        {
            var side = shell.Faces.ToArray().Single(use => use.Face == face);
            var trim = loops[faces[face.Index].Loops[0].Index].Edges.ToArray().Single(use => use.Edge == edge);
            return side.IsReversed ^ trim.IsReversed;
        }

        bool ProveGuide(SeparatedBossRootPiece piece, BrepFaceId added)
        {
            var edge = candidate.GetEdge(piece.Guide);
            var host = candidate.GetFace(plan.Wall);
            var round = candidate.GetFace(added);
            return TryReadSeparatedTrim(candidate, plan.Wall, piece.Guide, out var original) &&
                ReferenceEquals(original, piece.WallTrim) &&
                TryReadSeparatedTrim(candidate, added, piece.Guide, out var onRound) &&
                CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, original, host.Surface, host.Surface.ActiveSurfaceBounds,
                    edge.Interval, Math.Max(tolerance, edge.Tolerance / 2), cancellationToken, out _) &&
                CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, onRound, round.Surface, round.Surface.ActiveSurfaceBounds,
                    edge.Interval, tolerance, cancellationToken, out _, usePolynomialPieces: true);
        }

        bool ProveRib(BrepEdgeId id, BrepFaceId round, BrepFaceId planar, TorusPlaneIntersectionCurve proof)
        {
            var edge = candidate.GetEdge(id);
            var face = candidate.GetFace(planar);
            return ReferenceEquals(edge.Curve, proof.Curve) &&
                edge.Interval == SeparatedCurveClock(proof.Curve) &&
                TryReadSeparatedTrim(candidate, round, id, out var a) && ReferenceEquals(a, proof.TorusParameters) &&
                TryReadSeparatedTrim(candidate, planar, id, out var b) && ReferenceEquals(b, proof.PlaneParameters) &&
                face.Plane is { } plane && proof.TorusLiftDeviationBound <= tolerance / 4 &&
                ((RoundedInterval)proof.PlaneLiftDeviationBound).TightAdd(Brep.BoundEdgeTrimPlaneForm(plane, face.NurbsForm)).High <= tolerance;
        }
    }

    private static BrepEdge NewEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b, double tolerance) =>
        new(curve, SeparatedCurveClock(curve), a, b) { Tolerance = tolerance };

    private static ICurve3d Horizontal(BSplineCurve curve, double v) =>
        BossRootLineUv(new(curve.DomainStart, v, 0), new(curve.DomainEnd, v, 0), SeparatedCurveClock(curve));

    private static ICurve3d Vertical(BSplineCurve curve, double u) =>
        BossRootLineUv(new(u, curve.DomainStart, 0), new(u, curve.DomainEnd, 0), SeparatedCurveClock(curve));

    private static bool ReadSeparatedFloorClock(Brep body, BrepEdgeId id, BrepVertexId from, Point3d point,
        double tolerance, out double clock)
    {
        clock = 0;
        var source = body.GetEdge(id);
        if (!OtherSeparatedVertex(source, from).HasValue || !IsSeparatedAffine(source) ||
            body.ClosestPointOnEdge(id, point, 0) is not { EdgeParameter: { } candidate } hit ||
            !(hit.Distance <= tolerance / 8 && source.Interval.Min < candidate && candidate < source.Interval.Max))
            return false;
        clock = candidate;
        return true;
    }

    private static bool TryProveSeparatedPlaneLift(BrepFace face, BSplineCurve curve, BSplineCurve trim,
        double tolerance, out double gap)
    {
        gap = 0;
        if (face.Plane is not { } plane || face.ModeledDomain is not { } domain ||
            curve.Degree != trim.Degree || !curve.Knots.SequenceEqual(trim.Knots) ||
            !curve.Weights.SequenceEqual(trim.Weights) || curve.ControlPoints.Length != trim.ControlPoints.Length)
            return false;
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        for (var i = 0; i < curve.ControlPoints.Length; i++)
        {
            if (!curve.Weights.IsEmpty && (!(curve.Weights[i] > 0) || !double.IsFinite(curve.Weights[i])))
                return false;
            var uv = trim.ControlPoints[i];
            domain = domain.Include(new(uv.X, uv.Y));
            var lifted = origin + u * uv.X + v * uv.Y;
            gap = Math.Max(gap, (new RoundedVector3d(curve.ControlPoints[i]) - lifted).ScaledLength().High);
        }
        return ((RoundedInterval)gap).TightAdd(Brep.BoundEdgeTrimPlaneForm(plane, plane.CreatePatch(domain))).High <= tolerance;
    }
}
