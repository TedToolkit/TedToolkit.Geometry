// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Closes the two-edge concave chain of solidcore-ops/tests/blend.rs::stair_twin_rolled.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundThreeEdgeStairSecond(Brep stock, BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] added)
    {
        result = null;
        added = [];
        token.ThrowIfCancellationRequested();
        if (!TryPrepareThreeEdgeStairSecond(stock, first, second, tolerance, token, out var proof))
            return false;

        try
        {
            var lineFirst = stock.GetEdge(first.Edge).CurveLabel is null;
            var guide = lineFirst ? first.Edge : second.Edge;
            var rib = lineFirst ? second.Edge : first.Edge;
            var oldGuide = stock.GetEdge(guide);
            var oldRib = stock.GetEdge(rib);
            if (oldGuide is not { StartVertex: { } a, EndVertex: { } b, MassAttribute: null } ||
                oldRib is not { StartVertex: { } c, EndVertex: { } d, MassAttribute: null } ||
                new[] { a, b }.Intersect([c, d]).ToArray() is not [var nearTop] ||
                new[] { a, b, c, d }.Any(id => stock.GetVertex(id).MassAttribute is not null))
                return false;

            var far = a == nearTop ? b : a;
            var nearSide = c == nearTop ? d : c;
            var reach = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
                Math.Max(1, stock.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude))));
            if (!TryReadBoreLedgeEnd(stock, guide, proof.Ledge, proof.FrontId, far, out var end) ||
                end.TopNeighbor != end.BoreNeighbor ||
                !ProvesThreeEdgeStairStock(stock, rib, end, proof, reach, tolerance, token))
                return false;

            var made = CloseThreeEdgeStairSecond(stock, guide, rib, nearTop, nearSide, end, proof, reach, tolerance, token);
            if (made is null)
                return false;
            var torus = new BrepFaceId(stock.Faces.Length);
            var straight = new BrepFaceId(torus.Index + 1);
            result = made;
            added = [torus, straight];
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool ProvesThreeEdgeStairStock(Brep body, BrepEdgeId selectedRib, BoreLedgeEnd end,
        ThreeEdgeStairSecondGeometry proof, double reach, double tolerance, CancellationToken token)
    {
        var torus = (TorusFaceLabel)proof.Torus.Label;
        var r = torus.MinorRadius;
        var frame = torus.Frame;
        var away = frame.ZAxis;
        var up = frame.XAxis;
        var inward = frame.YAxis.Scale(-1);
        var corner = frame.Origin.Along(away, -r).Along(inward, -r).Along(up, r);
        var local = body.Vertices.ToArray().Select(vertex =>
        {
            var p = vertex.Point.OffsetFrom(corner);
            return new Point3d(p.Dot(inward), p.Dot(away), p.Dot(up));
        }).ToArray();
        var width = r + proof.Straight.ModeledDomain.V.Length;
        var length = local.Max(point => point.Y);
        var back = local.Min(point => point.Y);
        var floor = local.Min(point => point.Z);
        var roof = local.Max(point => point.Z);
        if (!(reach > 0 && back < -8 * tolerance && length > r + 8 * tolerance &&
              floor < -r - 8 * tolerance && roof > r + 8 * tolerance))
            return false;
        Point3d[] expected =
        [
            new(0, length, floor), new(0, back, floor), new(width, back, floor), new(width, length, floor),
            new(r, length, 0), new(width, length, 0), new(width, 0, 0), new(r, 0, 0),
            new(0, 0, roof), new(0, back, roof), new(width, back, roof), new(width, 0, roof),
            new(0, 0, -r), new(0, length, -r),
        ];
        if (expected.Any(point => local.Count(candidate => NearBoreRollover(point, candidate, reach)) != 1))
            return false;

        // The other five outward supports must be the stock's bounding planes.
        (Vector3d Axis, double Position)[] sides = [(up, floor), (up, roof), (away, back), (away, length), (inward, width)];
        var found = new HashSet<int>();
        var extent = Math.Max(width, Math.Max(length - back, roof - floor));
        for (var i = 0; i < body.Faces.Length; ++i)
        {
            var id = new BrepFaceId(i);
            if (!HasSimpleBoreLedgeLoop(body, id))
                return false;
            if (id == proof.Convex || id == proof.Ledge || id == proof.CliffId || id == proof.FrontId)
                continue;
            if (body.GetFace(id).Plane is not { } plane || !TryReadPlaneNormal(plane, out var normal))
                return false;
            var delta = plane.Origin.OffsetFrom(corner);
            var sizes = Enumerable.Range(0, sides.Length).Where(side => normal.Cross(sides[side].Axis).Length * extent <= reach &&
                Math.Abs(delta.Dot(sides[side].Axis) - sides[side].Position) <= reach).ToArray();
            if (sizes is not [var match] || !found.Add(match) || (id == end.TopNeighbor) != (match == sides.Length - 1))
                return false;
        }

        var arcs = 0;
        for (var i = 0; i < body.Edges.Length; ++i)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            var edge = body.GetEdge(id);
            if (edge is not { StartVertex: { } a, EndVertex: { } b } || a == b ||
                !HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: false, token))
                return false;
            var p = body.GetVertex(a).Point;
            var q = body.GetVertex(b).Point;
            if (edge.CurveLabel is not Circle3d)
            {
                if (edge.CurveLabel is not null || !FollowsBoxSegment(edge, p, q, reach))
                    return false;
                continue;
            }

            ++arcs;
            var y = id == selectedRib ? 0 : length;
            var center = corner.Along(inward, r).Along(up, -r).Along(away, y);
            if (!TryReadOpenCircle(edge, reach, out var circle, out var sweep) ||
                !NearBoreRollover(circle.Center, center, reach) || circle.Frame.ZAxis.Cross(away).Length * r > reach ||
                Math.Abs(circle.Radius - r) > reach || Math.Abs(sweep - Math.PI / 2) * r > reach ||
                !((NearBoreRollover(p, center.Along(up, r), reach) && NearBoreRollover(q, center.Along(inward, -r), reach)) ||
                  (NearBoreRollover(q, center.Along(up, r), reach) && NearBoreRollover(p, center.Along(inward, -r), reach))))
                return false;
        }
        return arcs == 2 && body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            body.CheckOutwardSolid(cancellationToken: token).IsOutward;
    }

    private static Brep? CloseThreeEdgeStairSecond(Brep stock, BrepEdgeId guide, BrepEdgeId rib, BrepVertexId nearTop,
        BrepVertexId nearSide, BoreLedgeEnd end, ThreeEdgeStairSecondGeometry proof, double reach, double tolerance, CancellationToken token)
    {
        var torus = proof.Torus;
        var straight = proof.Straight;
        var limits = straight.ModeledDomain;
        var a = limits.Min;
        var b = limits.Max;
        var sideNear = new Point2d(b.X, a.Y);
        var topFar = new Point2d(a.X, b.Y);
        var topBound = straight.Spline.CreateIsoCurveAtU(a.X);
        var frontBound = straight.Spline.CreateIsoCurveAtU(b.X);
        var farBound = straight.Spline.CreateIsoCurveAtV(b.Y);
        var farTop = topBound.ControlPoints[^1];
        var farFront = frontBound.ControlPoints[^1];
        if (!TryReadThreeEdgeStairStation(stock, end.TopEdge, farTop, reach, out var endTop) ||
            !TryReadThreeEdgeStairStation(stock, end.BoreEdge, farFront, reach, out var endFront) ||
            !TryProveThreeEdgeStairNewPlanarTrim(stock, proof.Ledge, topBound, proof.TopRail, end.TopEdge, inside: true,
                reach, tolerance, token, out var heldTopUv) ||
            !TryProveThreeEdgeStairNewPlanarTrim(stock, proof.FrontId, frontBound, null, end.BoreEdge, inside: true,
                reach, tolerance, token, out var heldFrontUv) ||
            !TryProveThreeEdgeStairNewPlanarTrim(stock, end.TopNeighbor, farBound, end.TopEdge, end.BoreEdge, inside: false,
                reach, tolerance, token, out var heldFarUv))
            return null;

        var vertices = stock.Vertices.ToArray().ToList();
        var d = AddVertex(proof.Front.Curve.ControlPoints[0]);
        var s = AddVertex(proof.Cliff.Curve.ControlPoints[^1]);
        var k = AddVertex(farFront);
        vertices[nearTop.Index] = new(proof.ConvexJoint.Curve.ControlPoints[0]) { Tolerance = reach };
        vertices[nearSide.Index] = new(proof.ConvexJoint.Curve.ControlPoints[^1]) { Tolerance = reach };
        vertices[end.Vertex.Index] = new(farTop) { Tolerance = reach };

        var edges = stock.Edges.ToArray().ToList();
        if (!Clip(proof.TopRail, nearTop, nearTop, proof.TopStation) || !Clip(proof.SideRail, nearSide, nearSide, proof.SideStation) ||
            !Clip(proof.Seam, nearSide, s, proof.SeamStation) || !Clip(end.TopEdge, end.Vertex, end.Vertex, endTop) ||
            !Clip(end.BoreEdge, end.Vertex, k, endFront))
            return null;
        edges[guide.Index] = Edge(topBound, nearTop, end.Vertex);
        edges[rib.Index] = Edge(proof.ConvexJoint.Curve, nearTop, nearSide);
        var front = AddEdge(proof.Front.Curve, d, s);
        var cliff = AddEdge(proof.Cliff.Curve, nearSide, s);
        var common = AddEdge(proof.StraightJoint.Curve, nearTop, d);
        var rail = AddEdge(frontBound, d, k);
        var cap = AddEdge(farBound, end.Vertex, k);
        foreach (var id in new[] { rib, front, common, cap })
        {
            if (!TryReadOpenCircle(edges[id.Index], reach, out var circle, out _))
                return null;
            edges[id.Index] = edges[id.Index] with { CurveLabel = circle };
        }

        BrepEdgeId[] clipped = [proof.TopRail, proof.SideRail, proof.Seam, end.TopEdge, end.BoreEdge];
        var loops = stock.Loops.ToArray().ToList();
        if (!Rewrite(proof.Ledge, [guide], [(guide, heldTopUv)]) ||
            !Rewrite(proof.FrontId, [guide, rib], [(rail, heldFrontUv), (front, proof.Front.OwnerParameters)]) ||
            !Rewrite(proof.CliffId, [], [(cliff, proof.Cliff.OwnerParameters)]) ||
            !Rewrite(proof.Convex, [rib], [(rib, proof.ConvexJoint.CylinderParameters)]) ||
            !Rewrite(end.TopNeighbor, [], [(cap, heldFarUv)]))
            return null;

        var torusLoop = AddLoop(new([
            Trim(rib, false, proof.ConvexJoint.TorusParameters), Trim(cliff, false, proof.Cliff.TorusParameters),
            Trim(front, true, proof.Front.TorusParameters), Trim(common, true, proof.StraightJoint.TorusParameters),
        ]));
        var straightLoop = AddLoop(new([
            Trim(common, false, proof.StraightJoint.CylinderParameters), Linear(rail, false, sideNear, b),
            Linear(cap, true, topFar, b), Linear(guide, true, a, topFar),
        ]));
        var faces = stock.Faces.ToArray().ToList();
        var torusFace = new BrepFaceId(faces.Count);
        var straightFace = new BrepFaceId(faces.Count + 1);
        var shells = stock.Shells.ToArray();
        (bool Torus, bool Straight)? primary = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            if (!shell.WireEdges.IsEmpty || shell.Vertex is not null || shell.AuthoredFaces.Length != shell.Faces.Length)
                return null;
            var torusSides = new[] { OppositeUse(shell, proof.CliffId, torusLoop, cliff),
                OppositeUse(shell, proof.FrontId, torusLoop, front), OppositeUse(shell, proof.Convex, torusLoop, rib) };
            var straightSides = new[] { OppositeUse(shell, proof.Ledge, straightLoop, guide),
                OppositeUse(shell, proof.FrontId, straightLoop, rail), OppositeUse(shell, end.TopNeighbor, straightLoop, cap) };
            if (torusSides.Distinct().Count() != 1 || straightSides.Distinct().Count() != 1 || torusSides[0] != straightSides[0])
                return null;
            if (!stock.GetRegion(shell.Region).IsVoid)
                primary = (torusSides[0], straightSides[0]);
            shells[i] = new(shell.Region, [.. shell.Faces, new(torusFace, torusSides[0]), new(straightFace, straightSides[0])]);
        }
        if (primary is not { } sides)
            return null;
        faces.Add(new(torus.Spline, [torusLoop], sides.Torus, modeledDomain: torus.ModeledDomain, surfaceLabel: torus.Label));
        faces.Add(new(straight.Spline, [straightLoop], sides.Straight, modeledDomain: straight.ModeledDomain, surfaceLabel: straight.Label));

        var radial = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < stock.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == guide || id == rib || stock.GetAuthoredRadialUses(i) is not { } old)
                continue;
            radial[i] = Array.ConvertAll(old, use => use with
            {
                TrimIndex = FindRolloverTrim(loops[faces[use.Face.Index].Loops[use.LoopIndex].Index], id),
            });
        }

        var edgeArray = edges.ToArray();
        var loopArray = loops.ToArray();
        var faceArray = faces.ToArray();
        var regions = stock.Regions.ToArray();
        var candidate = new Brep(vertices.ToArray(), edgeArray, loopArray, faceArray, shells, regions, radial, tolerance: stock.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [nearTop, nearSide, end.Vertex, d, s, k], reach, out var covered))
            return null;
        candidate = new Brep(covered, edgeArray, loopArray, faceArray, shells, regions, radial, tolerance: stock.Tolerance)
            .ReanchorAuthoredRadialUses(token);

        return ProvesPlanarLedgeAssemblyTrims(stock, candidate, clipped, [guide, rib, front, cliff, common, rail, cap], tolerance, token) &&
            candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            candidate.CheckOutwardSolid(cancellationToken: token).IsOutward ? candidate : null;

        BrepVertexId AddVertex(Point3d point)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point) { Tolerance = reach });
            return id;
        }

        BrepEdge Edge(BSplineCurve curve, BrepVertexId from, BrepVertexId to) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), from, to) { Tolerance = tolerance };

        BrepEdgeId AddEdge(BSplineCurve curve, BrepVertexId from, BrepVertexId to)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(Edge(curve, from, to));
            return id;
        }

        BrepLoopId AddLoop(BrepLoop loop)
        {
            var id = new BrepLoopId(loops.Count);
            loops.Add(loop);
            return id;
        }

        bool Clip(BrepEdgeId id, BrepVertexId from, BrepVertexId to, double station)
        {
            var old = stock.GetEdge(id);
            if (!(old.Interval.Min < station && station < old.Interval.Max) || old.StartVertex != from && old.EndVertex != from)
                return false;
            if (!NearBoreRollover(old.Curve.Evaluate(station), vertices[to.Index].Point, reach))
                return false;
            var keep = old.StartVertex == from ? old with { StartVertex = to, Interval = new(station, old.Interval.Max) } :
                old with { EndVertex = to, Interval = new(old.Interval.Min, station) };
            edges[id.Index] = keep.WithNativeCarrier(old.IsNativeBareLine, old.NativeLineBasis);
            return true;
        }

        bool Rewrite(BrepFaceId owner, BrepEdgeId[] removed, (BrepEdgeId Id, BSplineCurve Parameters)[] insert)
        {
            token.ThrowIfCancellationRequested();
            var id = stock.GetFace(owner).Loops[0];
            var loop = stock.GetLoop(id);
            var originals = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim)
                .Where(trim => trim.Edge is { } original && !removed.Contains(original)).ToDictionary(trim => trim.Edge!.Value);
            var newCurves = insert.ToDictionary(item => item.Id, item => item.Parameters);
            var pending = originals.Keys.Concat(newCurves.Keys).ToHashSet();
            var first = originals.Values.First();
            var next = first.Edge!.Value;
            var reversed = first.IsReversed;
            var start = DirectedVertex(next, reversed, end: false);
            var current = start;
            var boundary = new List<BrepTrim>();
            while (pending.Remove(next))
            {
                if (originals.TryGetValue(next, out var prior))
                {
                    if (prior.IsReversed != reversed)
                        return false;
                    if (clipped.Contains(next))
                    {
                        var source = prior.ParameterCurve is BoundedUvCurve old ? old.Source : prior.ParameterCurve;
                        prior = prior with { ParameterCurve = new BoundedUvCurve(source, edges[next.Index].Interval) };
                    }
                    boundary.Add(prior);
                }
                else
                    boundary.Add(Trim(next, reversed, newCurves[next]));

                current = DirectedVertex(next, reversed, end: true);
                if (current == start)
                    break;
                if (pending.Where(edge => TouchesBoreLedgeVertex(edges[edge.Index], current)).ToArray() is not [var following])
                    return false;
                next = following;
                reversed = edges[next.Index].EndVertex == current;
            }
            if (pending.Count != 0 || current != start)
                return false;
            loops[id.Index] = new(boundary.ToArray());
            return true;
        }

        BrepVertexId DirectedVertex(BrepEdgeId edge, bool reversed, bool end)
        {
            var item = edges[edge.Index];
            return (end != reversed ? item.EndVertex : item.StartVertex)!.Value;
        }

        static BrepTrim Trim(BrepEdgeId id, bool reversed, ICurve3d uv) => new(id, null, reversed, uv);

        BrepTrim Linear(BrepEdgeId id, bool reversed, Point2d from, Point2d to) =>
            Trim(id, reversed, StairSectionParameters(edges[id.Index].Interval, from, to));

        bool OppositeUse(BrepShell shell, BrepFaceId owner, BrepLoopId added, BrepEdgeId edge)
        {
            var original = loops[stock.GetFace(owner).Loops[0].Index];
            var newLoop = loops[added.Index];
            return !(original.GetTrim(FindRolloverTrim(original, edge)).IsReversed ^
                newLoop.GetTrim(FindRolloverTrim(newLoop, edge)).IsReversed ^
                shell.Faces.ToArray().Single(use => use.Face == owner).IsReversed);
        }
    }

    private static bool TryProveThreeEdgeStairNewPlanarTrim(Brep body, BrepFaceId owner, BSplineCurve curve,
        BrepEdgeId? fromEdge, BrepEdgeId? toEdge, bool inside, double reach, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out BSplineCurve? uv)
    {
        uv = null;
        var face = body.GetFace(owner);
        if (face.Plane is not { } plane || face.ModeledDomain is not { } limits ||
            CertifiedFaceTrims.TryCreate(body, face, cancellationToken: token) is not { } trims)
            return false;
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var controls = new Point3d[curve.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var point = curve.ControlPoints[i];
            var p = limits.Clamp(plane.GetParameters(point));
            if (!NearBoreRollover(plane.Evaluate(p.X, p.Y), point, reach))
                return false;
            controls[i] = EmbedBoreRolloverUv(p);
        }
        var form = BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
        var from = fromEdge.HasValue ? curve.ControlPoints[0] : (Point3d?)null;
        var to = toEdge.HasValue ? curve.ControlPoints[^1] : (Point3d?)null;
        if (fromEdge is { } a && !BoreLedgeEndpointIsIsolated(body, face, BoreLedgeSpliceEnd.On(a), from!.Value, tolerance, token) ||
            toEdge is { } b && !BoreLedgeEndpointIsIsolated(body, face, BoreLedgeSpliceEnd.On(b), to!.Value, tolerance, token) ||
            !ProvesBoreRolloverLift(curve, form, face.Surface, tolerance / 8, token))
            return false;
        if (inside ? !BoreLedgeCurveOccupiesSide(new(face), trims, form, range, inside: true, from, to, tolerance, token) :
            fromEdge is not { } first || toEdge is not { } last || !ProvesThreeEdgeStairFarCap(body, owner, form, first, last, tolerance, token))
            return false;
        uv = form;
        return true;
    }

    private static bool ProvesThreeEdgeStairFarCap(Brep body, BrepFaceId owner, BSplineCurve curve, BrepEdgeId first, BrepEdgeId last,
        double tolerance, CancellationToken token)
    {
        // The cap is a single positive-weight rational quarter. Its tangent control
        // may lie on the adjacent ray, but every interior Bernstein weight is positive.
        if (curve.Degree != 2 || curve.ControlPoints.Length != 3 || curve.Weights.ToArray().Any(weight => !(weight > 0)))
            return false;
        var box = Bounds2d.Empty;
        foreach (var point in curve.ControlPoints)
            box = box.Include(new(point.X, point.Y));
        var loop = body.GetLoop(body.GetFace(owner).Loops[0]);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            token.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id)
                return false;
            var range = body.GetEdge(id).Interval;
            if (id == first || id == last)
            {
                var at = id == first ? curve.ControlPoints[0] : curve.ControlPoints[^1];
                var other = id == first ? curve.ControlPoints[^1] : curve.ControlPoints[0];
                if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, range) is not { } source ||
                    !(Separates(source, at.X, other.X, u: true) || Separates(source, at.Y, other.Y, u: false)))
                    return false;
                continue;
            }
            if (!CertifiedCurveSegments.TryReadProfile(trim.ParameterCurve, range, out var nets) || nets.Count == 0)
                return false;
            foreach (var net in nets)
                if (!TryReadBoreLedgeControlBox(net, out var remote) || box.TryIntersect(remote, out _))
                    return false;
        }
        var mid = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
        return body.ClassifyFaceUv(owner, new(mid.X, mid.Y), tolerance).Location == BrepFacePointLocation.Outside;

        bool Separates(BSplineCurve source, double station, double other, bool u)
        {
            if (other == station || source.ControlPoints.ToArray().Any(point => (u ? point.X : point.Y) != station))
                return false;
            var control = curve.ControlPoints[1];
            return Math.Sign(other - station) * ((u ? control.X : control.Y) - station) >= 0;
        }
    }
}
