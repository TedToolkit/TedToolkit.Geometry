// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct BoreLedgeSpliceEnd(BrepEdgeId? Edge, BrepVertexId? Vertex)
    {
        internal static BoreLedgeSpliceEnd On(BrepEdgeId edge) => new(edge, null);
        internal static BoreLedgeSpliceEnd At(BrepVertexId vertex) => new(null, vertex);
    }

    private readonly record struct BoreLedgeSplice(BrepEdgeId Edge, BoreLedgeSpliceEnd Start, BoreLedgeSpliceEnd End);

    private static bool BoreLedgeEditedTrimsClear(Brep first, Brep final, BoreLedgePairSite site, ConvexBoreLedgeRound pass,
        BrepEdgeId straightFront, BrepEdgeId straightEnd, BrepEdgeId curvedCliff, BrepEdgeId planarCliff, BrepEdgeId capSeam,
        double limit, CancellationToken token)
    {
        var on = BoreLedgeSpliceEnd.On;
        var atW = BoreLedgeSpliceEnd.At(site.Corner);
        return BoreLedgeFarCapIsReflex(first, site) &&
            Check(pass.Top, inside: true, [new(pass.Remainder, on(pass.TopRail), on(site.FarTop))]) &&
            Check(pass.Round, inside: true, [new(pass.EndRib, on(pass.TopRail), on(pass.BoreRail))]) &&
            Check(pass.Front, inside: true, [new(pass.CliffArc, default, on(site.FrontCliff)), new(straightFront, default, on(site.FarFront))],
                proveHistoricJoins: true, spliceJoin: site.Corner) &&
            Check(site.FarCap, inside: false, [new(straightEnd, on(site.FarTop), on(site.FarFront))]) &&
            Check(pass.Bore, inside: false, [new(curvedCliff, on(pass.BoreRail), default), new(capSeam, atW, default)], proveHistoricJoins: true) &&
            Check(pass.Cliff, inside: false, [new(planarCliff, default, on(site.FrontCliff)), new(capSeam, atW, default)]);

        bool Check(BrepFaceId id, bool inside, ReadOnlySpan<BoreLedgeSplice> splices, bool proveHistoricJoins = false,
            BrepVertexId? spliceJoin = null)
        {
            token.ThrowIfCancellationRequested();
            var held = first.GetFace(id);
            var current = final.GetFace(id);
            if (!ReferenceEquals(held.Surface, current.Surface))
                return false;
            var support = new BrepFaceSurface3d(held);
            var trims = CertifiedFaceTrims.TryCreate(first, held, cancellationToken: token);
            if (trims is null)
            {
                if (!proveHistoricJoins)
                    return false;
                var changed = new List<Bounds2d>();
                foreach (var splice in splices)
                {
                    var curve = Curve(splice.Edge);
                    if (!CertifiedCurveSegments.TryReadProfile(curve, final.GetEdge(splice.Edge).Interval, out var nets) || nets.Count == 0)
                        return false;
                    foreach (var net in nets)
                    {
                        if (!TryReadBoreLedgeControlBox(net, out var cell))
                            return false;
                        changed.Add(cell);
                    }
                }
                trims = ReadBoreLedgeProofTrims(first, held, spliceJoin, changed, limit, token);
                if (trims is null)
                    return false;
            }
            foreach (var splice in splices)
            {
                var curve = Curve(splice.Edge);
                var edge = final.GetEdge(splice.Edge);
                if (!Attachment(id, splice.Start, edge.StartVertex, out var start) ||
                    !Attachment(id, splice.End, edge.EndVertex, out var end) ||
                    !BoreLedgeCurveOccupiesSide(support, trims, curve, edge.Interval, inside, start, end, limit, token))
                    return false;
            }
            return true;

            ICurve3d Curve(BrepEdgeId edge)
            {
                var use = final.GetRadialEdgeUses(edge).ToArray().Single(radial => radial.Face == id);
                return final.GetLoop(current.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            }
        }

        bool Attachment(BrepFaceId owner, BoreLedgeSpliceEnd expected, BrepVertexId? endpoint, out Point3d? point)
        {
            point = null;
            if (expected == default)
                return true;
            if (endpoint is not { } id)
                return false;
            var end = final.GetVertex(id).Point;
            if (expected.Edge is { } old)
            {
                var range = first.GetEdge(old).Interval;
                if (!first.GetFaceEdgeIds(owner).Contains(old) ||
                    first.ClosestPointOnEdge(old, end, 0) is not { Distance: var gap, EdgeParameter: { } t } ||
                    gap > limit / 10 || !(range.Min < t && t < range.Max))
                    return false;
            }
            else if (expected.Vertex != id || first.GetVertex(id).Point != end ||
                !first.GetFaceEdgeIds(owner).Any(edge => TouchesBoreLedgeVertex(first.GetEdge(edge), id)))
                return false;
            if (!BoreLedgeEndpointIsIsolated(first, first.GetFace(owner), expected, end, limit, token))
                return false;
            point = end;
            return true;
        }
    }

    private static bool BoreLedgeFarCapIsReflex(Brep body, BoreLedgePairSite site)
    {
        var loop = body.GetLoop(body.GetFace(site.FarCap).Loops[0]);
        if (!Read(site.FarTop, out var first, out var firstLeaves) || !Read(site.FarFront, out var second, out var secondLeaves) ||
            firstLeaves == secondLeaves)
            return false;
        var (arrives, leaves) = firstLeaves ? (second, first) : (first, second);
        return new RoundedVector3d(arrives).Cross(new RoundedVector3d(leaves)).Z.High < 0;

        bool Read(BrepEdgeId id, out Vector3d direction, out bool leaves)
        {
            direction = default;
            leaves = false;
            var trim = loop.GetTrim(FindRolloverTrim(loop, id));
            var edge = body.GetEdge(id);
            if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not
                { Degree: 1, ControlPoints.Length: 2 } uv)
                return false;
            // Positive weights preserve the directed line segment in the authored chart.
            var curve = uv.ControlPoints[1].OffsetFrom(uv.ControlPoints[0]);
            direction = trim.IsReversed ? curve.Scale(-1) : curve;
            leaves = (trim.IsReversed ? edge.EndVertex : edge.StartVertex) == site.FarCorner;
            return direction.Length > 0;
        }
    }

    private static CertifiedFaceTrims? ReadBoreLedgeProofTrims(Brep body, BrepFace face, BrepVertexId? spliceJoin,
        List<Bounds2d> changed, double limit, CancellationToken token)
    {
        if (face.Loops is not [var id] || face.Plane is null && face.SurfaceLabel is not CylinderFaceLabel)
            return null;
        var loop = body.GetLoop(id);
        var support = new BrepFaceSurface3d(face);
        var roundoff = 128 * (double.BitIncrement(1) - 1) * Math.Max(support.Domain.MaximumLength, support.Domain.MaximumMagnitude);
        var withJoin = new List<BrepTrim>(loop.TrimCount);
        for (var i = 0; i < loop.TrimCount; ++i)
        {
            token.ThrowIfCancellationRequested();
            var a = loop.GetTrim(i);
            var b = loop.GetTrim((i + 1) % loop.TrimCount);
            withJoin.Add(a);
            if (a.Edge is not { } aId || b.Edge is not { } bId)
                return null;
            var before = body.GetEdge(aId);
            var after = body.GetEdge(bId);
            if ((a.IsReversed ? before.StartVertex : before.EndVertex) is not { } v ||
                (b.IsReversed ? after.EndVertex : after.StartVertex) != v ||
                !ReadEnd(a, start: false, out var from) || !ReadEnd(b, start: true, out var to))
                return null;
            var box = from.Bounds.Union(to.Bounds);
            if (from.Point == to.Point || box.MaximumLength <= roundoff)
                continue;
            var anchor = body.GetVertex(v);
            var room = Math.Min(anchor.Tolerance, limit / 4);
            if (!(room > 0) || !BoreLedgeUvIsInEndpoint(support, box, anchor.Point, room) ||
                (v != spliceJoin && changed.Any(cell => !cell.IsDisjointFrom(box, roundoff))) ||
                !BoreLedgeEndpointIsIsolated(body, face, BoreLedgeSpliceEnd.At(v), anchor.Point, room, token))
                return null;
            // This connector closes only the proof loop. Every inherited connector stays away from the edit.
            withJoin.Add(new(null, v, false, new BSplineCurve2d(1, [from.Point, to.Point], [0, 0, 1, 1])));
        }
        if (withJoin.Count == loop.TrimCount)
            return null;
        var loops = body.Loops.ToArray();
        loops[id.Index] = new(withJoin.ToArray());
        var proof = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), loops, body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), tolerance: body.Tolerance);
        return CertifiedFaceTrims.TryCreate(proof, face, cancellationToken: token);

        static bool ReadEnd(BrepTrim trim, bool start, out (Point2d Point, Bounds2d Bounds) result)
        {
            result = default;
            var from = start != trim.IsReversed;
            var t = from ? trim.ParameterCurve.DomainStart : trim.ParameterCurve.DomainEnd;
            var side = from ? SplineKnotSide.Right : SplineKnotSide.Left;
            if (!CertifiedCurveSegments.TryGetPoint(trim.ParameterCurve, t, side, out var enclosure))
                return false;
            var point = trim.ParameterCurve.Evaluate(t, side);
            result = (new(point.X, point.Y), new(enclosure.X.Low, enclosure.Y.Low, enclosure.X.High, enclosure.Y.High));
            return true;
        }
    }

    private static bool BoreLedgeCurveOccupiesSide(BrepFaceSurface3d support, CertifiedFaceTrims trims,
        ICurve3d uv, ParameterInterval range, bool inside, Point3d? start, Point3d? end, double limit, CancellationToken token)
    {
        // Only the ordered cells of continuous new trims carry the endpoint privileges.
        var embedded = uv as BSplineCurve ?? BrepCurveGeometry.ReadExactAffineSpline(uv, range);
        if (embedded is null || embedded.Knots.ToArray().Any(knot => range.Min < knot && knot < range.Max && embedded.HasPointQueryBreak(knot)) ||
            !CertifiedCurveSegments.TryRead(uv, range, reversed: false, subdivisionDepth: 0, out var nets) || nets.Count == 0)
            return false;
        var pending = new Stack<(RoundedSplineControl[] Net, int Depth, bool Start, bool End)>();
        for (var i = nets.Count - 1; i >= 0; --i)
            pending.Push((nets[i], 0, i == 0, i == nets.Count - 1));
        var evaluated = 0;
        while (pending.TryPop(out var piece))
        {
            token.ThrowIfCancellationRequested();
            if (++evaluated > 4096 || !TryReadBoreLedgeControlBox(piece.Net, out var box))
                return false;
            if (trims.Classify(box) == inside)
                continue;
            if (piece.Start && start is { } a && BoreLedgeUvIsInEndpoint(support, box, a, limit) ||
                piece.End && end is { } b && BoreLedgeUvIsInEndpoint(support, box, b, limit))
                continue;
            if (piece.Depth >= 30)
                return false;
            var (left, right) = SetbackBoundaryClearance.Split(piece.Net);
            pending.Push((right, piece.Depth + 1, false, piece.End));
            pending.Push((left, piece.Depth + 1, piece.Start, false));
        }
        return true;
    }

    private static bool BoreLedgeEndpointIsIsolated(Brep body, BrepFace face, BoreLedgeSpliceEnd allowed, Point3d point,
        double room, CancellationToken token)
    {
        var loop = body.GetLoop(face.Loops[0]);
        var support = new BrepFaceSurface3d(face);
        var margin = ((RoundedInterval)room).TightAdd(body.Tolerance).High;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id)
                return false;
            var edge = body.GetEdge(id);
            if (id == allowed.Edge || allowed.Vertex is { } v && TouchesBoreLedgeVertex(edge, v))
                continue;
            if (!CertifiedCurveSegments.TryReadProfile(trim.ParameterCurve, edge.Interval, out var nets) || nets.Count == 0)
                return false;
            var pending = new Stack<(RoundedSplineControl[] Net, int Depth)>(nets.Select(net => (net, 0)));
            var evaluated = 0;
            while (pending.TryPop(out var piece))
            {
                token.ThrowIfCancellationRequested();
                if (++evaluated > 4096 || !TryReadBoreLedgeControlBox(piece.Net, out var box) ||
                    !TryLiftBoreLedgeUvBox(support, box, out var spatial))
                    return false;
                var offset = new RoundedVector3d(new RoundedInterval(spatial.Min.X, spatial.Max.X),
                    new RoundedInterval(spatial.Min.Y, spatial.Max.Y), new RoundedInterval(spatial.Min.Z, spatial.Max.Z)) - new RoundedVector3d(point);
                if (offset.ScaledLength().Low > margin)
                    continue;
                if (piece.Depth == 24)
                    return false;
                var (left, right) = SetbackBoundaryClearance.Split(piece.Net);
                pending.Push((right, piece.Depth + 1));
                pending.Push((left, piece.Depth + 1));
            }
        }
        return true;
    }

    private static bool TryReadBoreLedgeControlBox(ReadOnlySpan<RoundedSplineControl> controls, out Bounds2d bounds)
    {
        bounds = Bounds2d.Empty;
        foreach (var control in controls)
        {
            if (!(control.Weight.Low > 0))
                return false;
            var point = control.Project();
            if (!point.X.IsFinite || !point.Y.IsFinite)
                return false;
            bounds = bounds.Union(new(point.X.Low, point.Y.Low, point.X.High, point.Y.High));
        }
        return bounds.IsValid;
    }

    private static bool BoreLedgeUvIsInEndpoint(BrepFaceSurface3d support, Bounds2d box, Point3d point, double limit)
    {
        if (!TryLiftBoreLedgeUvBox(support, box, out var enclosed))
            return false;
        var offset = new RoundedVector3d(new RoundedInterval(enclosed.Min.X, enclosed.Max.X),
            new RoundedInterval(enclosed.Min.Y, enclosed.Max.Y), new RoundedInterval(enclosed.Min.Z, enclosed.Max.Z)) - new RoundedVector3d(point);
        return offset.ScaledLength().High <= limit;
    }

    private static bool TryLiftBoreLedgeUvBox(BrepFaceSurface3d support, Bounds2d box, out Bounds3d spatial)
    {
        spatial = default;
        var domain = support.Domain;
        var slack = 32 * (double.BitIncrement(1) - 1) * Math.Max(1, domain.MaximumMagnitude);
        return box.IsContainedBy(domain, slack) && box.Expand(slack).TryIntersect(domain, out var local) &&
            support.TryGetCertifiedPieceBounds(local, out spatial);
    }
}
