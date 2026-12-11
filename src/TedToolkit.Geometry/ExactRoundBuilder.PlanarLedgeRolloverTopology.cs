// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lower single-cliff rollover in solidcore-ops/src/blend.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record PlanarLedgeAssemblySite(BrepEdgeRound Convex, BrepEdgeRound Concave, BrepVertexId Corner,
        BrepFaceId Top, BrepFaceId Cliff, BrepFaceId Front, BoreLedgeEnd ConvexEnd, BoreLedgeEnd ConcaveEnd,
        Vector3d Axis, Vector3d Inward, Vector3d Up, double Length, double Width);

    internal static bool TryAssemblePlanarLedgeRollover(Brep stock, BrepEdgeRound first, BrepEdgeRound second,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] added)
    {
        result = null;
        added = [];
        token.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        try
        {
            if (!TryReadPlanarLedgeAssemblySite(stock, first, second, tolerance, out var site) ||
                !TryPreparePlanarLedgeRolloverGeometry(stock.GetVertex(site.Corner).Point, site.Axis, site.Up,
                    site.Convex.Radius, site.Concave.Radius, stock.GetFace(site.Cliff), stock.GetFace(site.Front),
                    tolerance, token, out var geometry) ||
                !TryPreparePlanarLedgeOwnerTrims(stock, site.Cliff, site.Front, site.Corner, site.Concave.Edge,
                    geometry, tolerance, token, out var trims))
                return false;
            return TryClosePlanarLedgeRollover(stock, site, geometry, trims, tolerance, token, out result, out added);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadPlanarLedgeAssemblySite(Brep stock, BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        [NotNullWhen(true)] out PlanarLedgeAssemblySite? site)
    {
        site = null;
        if ((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length, stock.Loops.Length, stock.Shells.Length) !=
            (9, 20, 13, 9, 2) || stock.GetMaterialCensus() != (1, 0) || first.Edge == second.Edge ||
            !(first.Radius > 8 * tolerance && second.Radius > 8 * tolerance && double.IsFinite(first.Radius + second.Radius)) ||
            stock.GetEdge(first.Edge) is not { StartVertex: { } a, EndVertex: { } b, MassAttribute: null } ||
            stock.GetEdge(second.Edge) is not { StartVertex: { } c, EndVertex: { } d, MassAttribute: null } ||
            new[] { a, b }.Intersect([c, d]).ToArray() is not [var corner])
            return false;

        const double angle = 1e-5;
        var firstSign = stock.GetEdgeConvexityAtVertex(first.Edge, corner, angle);
        var secondSign = stock.GetEdgeConvexityAtVertex(second.Edge, corner, angle);
        if (firstSign is not { } sign || !secondSign.HasValue || firstSign == secondSign)
            return false;
        var (convex, concave) = sign ? (first, second) : (second, first);
        var convexOther = (a == corner ? b : a);
        var concaveOther = (c == corner ? d : c);
        if (!sign)
            (convexOther, concaveOther) = (concaveOther, convexOther);

        var convexUses = stock.GetRadialEdgeUses(convex.Edge).ToArray();
        var concaveUses = stock.GetRadialEdgeUses(concave.Edge).ToArray();
        if (convexUses is not [var a0, var a1] || concaveUses is not [var b0, var b1] ||
            a0.Face == a1.Face || b0.Face == b1.Face ||
            convexUses.Select(use => use.Face).Intersect(concaveUses.Select(use => use.Face)).ToArray() is not [var top])
            return false;
        var cliff = a0.Face == top ? a1.Face : a0.Face;
        var front = b0.Face == top ? b1.Face : b0.Face;
        if (!TryReadBoreLedgeEnd(stock, convex.Edge, top, cliff, convexOther, out var convexEnd) ||
            !TryReadBoreLedgeEnd(stock, concave.Edge, top, front, concaveOther, out var concaveEnd) ||
            convexEnd.TopNeighbor != convexEnd.BoreNeighbor || concaveEnd.TopNeighbor != concaveEnd.BoreNeighbor ||
            new[] { top, cliff, front, convexEnd.TopNeighbor, concaveEnd.TopNeighbor }.Distinct().Count() != 5 ||
            stock.GetVertex(convexOther).MassAttribute is not null || stock.GetVertex(concaveOther).MassAttribute is not null)
            return false;

        var w = stock.GetVertex(corner).Point;
        if (!stock.GetVertex(convexOther).Point.OffsetFrom(w).TryGetLengthAndDirection(out var length, out var axis) ||
            !stock.GetVertex(concaveOther).Point.OffsetFrom(w).TryGetLengthAndDirection(out var width, out var inward) ||
            !axis.Cross(inward).TryNormalizeDirection(out var up) ||
            !(length - concave.Radius > 8 * tolerance && width - convex.Radius > 8 * tolerance) ||
            Math.Abs(axis.Dot(inward)) * Math.Max(length, width) > tolerance / 8)
            return false;

        site = new(convex, concave, corner, top, cliff, front, convexEnd, concaveEnd, axis, inward, up, length, width);
        if (IsOrthogonalPlanarLedgeStock(stock, w, site, tolerance / 8))
            return true;
        site = null;
        return false;
    }

    private static bool IsOrthogonalPlanarLedgeStock(Brep body, Point3d corner, PlanarLedgeAssemblySite site, double reach)
    {
        var local = body.Vertices.ToArray().Select(vertex =>
        {
            var delta = vertex.Point.OffsetFrom(corner);
            return new Point3d(delta.Dot(site.Inward), delta.Dot(site.Axis), delta.Dot(site.Up));
        }).ToArray();
        var back = local.Min(point => point.Y);
        var floor = local.Min(point => point.Z);
        var roof = local.Max(point => point.Z);
        if (!(back < -reach && floor < -site.Convex.Radius - reach && roof > site.Concave.Radius + reach))
            return false;
        var expected = new Point3d[]
        {
            new(0, back, floor), new(site.Width, back, floor), new(0, site.Length, floor), new(site.Width, site.Length, floor),
            new(0, back, 0), new(0, 0, 0), new(site.Width, 0, 0), new(0, site.Length, 0), new(site.Width, site.Length, 0),
            new(0, back, roof), new(site.Width, back, roof), new(0, 0, roof), new(site.Width, 0, roof),
        };
        if (expected.Any(point => local.Count(candidate => candidate.OffsetFrom(point).Length <= reach) != 1))
            return false;

        for (var i = 0; i < body.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var face = body.GetFace(id);
            if (!HasSimpleBoreLedgeLoop(body, id) || face.Plane is not { } plane ||
                !TryReadPlaneNormal(plane, out var normal) ||
                !new[] { site.Axis, site.Inward, site.Up }.Any(axis =>
                    axis.Cross(normal).Length * Math.Max(site.Length, site.Width) <= reach))
                return false;
        }
        foreach (var edge in body.Edges)
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b ||
                !FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, reach))
                return false;
        return true;
    }

    private static bool TryClosePlanarLedgeRollover(Brep stock, PlanarLedgeAssemblySite site, PlanarLedgeRolloverGeometry geometry,
        PlanarLedgeOwnerTrims proof, double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result,
        out BrepFaceId[] added)
    {
        result = null;
        added = [];
        var torus = geometry.Torus;
        var torusFrame = ((TorusFaceLabel)torus.Label).Frame;
        var r1 = site.Convex.Radius;
        var r2 = site.Concave.Radius;
        var cylindricalDomain = new Bounds2d(0, 0, Math.PI / 2, site.Length - r2);
        var convex = SurfaceSplineForm.Create(new CylinderFaceLabel(torusFrame, r1), cylindricalDomain);
        var torusBounds = torus.ModeledDomain;
        var p = torus.Spline.Evaluate(torusBounds.U.Min, torusBounds.V.Min);
        if (!Frame3d.TryCreateFromStep(p.Along(site.Up, r2), site.Inward, site.Up.Scale(-1), out var concaveFrame))
            return false;
        var concave = SurfaceSplineForm.Create(new CylinderFaceLabel(concaveFrame, r2),
            new(0, 0, Math.PI / 2, site.Width - r1));

        var q = geometry.Cliff.Curve.ControlPoints[0];
        var u = geometry.Front.Curve.ControlPoints[0];
        var s = proof.SeamExtension.ControlPoints[^1];
        var p0 = site.ConvexEnd.Vertex;
        var k = site.ConcaveEnd.Vertex;
        var vertices = stock.Vertices.ToArray().ToList();
        var pNear = AppendVertex(p);
        var qNear = AppendVertex(q);
        var uNear = AppendVertex(u);
        var split = AppendVertex(s);
        var qFar = AppendVertex(At(convex, far: true, side: true));
        var l = AppendVertex(At(concave, far: true, side: true));
        vertices[p0.Index] = new(At(convex, far: true, side: false)) { Tolerance = tolerance };
        vertices[k.Index] = new(At(concave, far: true, side: false)) { Tolerance = tolerance };

        var edges = stock.Edges.ToArray().ToList();
        if (!Clip(site.ConvexEnd.TopEdge, p0, p0) || !Clip(site.ConvexEnd.BoreEdge, p0, qFar) ||
            !Clip(site.ConcaveEnd.TopEdge, k, k) || !Clip(site.ConcaveEnd.BoreEdge, k, l))
            return false;

        var convexTop = site.Convex.Edge;
        var concaveTop = site.Concave.Edge;
        edges[convexTop.Index] = Edge(Rail(convex, side: false), pNear, p0);
        edges[concaveTop.Index] = Edge(Rail(concave, side: false), pNear, k);
        var convexCliff = AppendEdge(Rail(convex, side: true), qNear, qFar);
        var concaveFront = AppendEdge(Rail(concave, side: true), uNear, l);
        var convexEnd = AppendEdge(End(convex), p0, qFar);
        var concaveEnd = AppendEdge(End(concave), k, l);
        var convexJoint = AppendEdge(torus.Spline.CreateIsoCurveAtV(torusBounds.V.Min), pNear, qNear);
        var concaveJoint = AppendEdge(torus.Spline.CreateIsoCurveAtU(torusBounds.U.Min), pNear, uNear);
        var cliffJoint = AppendEdge(geometry.Cliff.Curve, qNear, split);
        var frontJoint = AppendEdge(geometry.Front.Curve, uNear, split);
        var seamExtension = AppendEdge(proof.SeamExtension, site.Corner, split);

        var loops = stock.Loops.ToArray().ToList();
        var faces = stock.Faces.ToArray().ToList();
        faces[site.Cliff.Index] = geometry.Cliff.Owner;
        faces[site.Front.Index] = geometry.Front.Owner;
        if (!Rewrite(site.Top, [convexTop, concaveTop]) ||
            !Rewrite(site.Cliff, [convexCliff, cliffJoint, seamExtension]) ||
            !Rewrite(site.Front, [concaveFront, frontJoint, seamExtension]) ||
            !Rewrite(site.ConvexEnd.TopNeighbor, [convexEnd]) ||
            !Rewrite(site.ConcaveEnd.TopNeighbor, [concaveEnd]))
            return false;

        var convexLoop = AppendLoop(CylinderLoop(convex, convexJoint, convexCliff, convexEnd, convexTop));
        var torusLoop = AppendLoop(new(
        [
            Linear(convexJoint, false, torusBounds.Min, new(torusBounds.U.Max, torusBounds.V.Min)),
            new(cliffJoint, null, false, geometry.Cliff.TorusParameters),
            new(frontJoint, null, true, geometry.Front.TorusParameters),
            Linear(concaveJoint, true, torusBounds.Min, new(torusBounds.U.Min, torusBounds.V.Max)),
        ]));
        var concaveLoop = AppendLoop(CylinderLoop(concave, concaveJoint, concaveFront, concaveEnd, concaveTop));
        var convexId = new BrepFaceId(faces.Count);
        var torusId = new BrepFaceId(faces.Count + 1);
        var concaveId = new BrepFaceId(faces.Count + 2);
        var shells = stock.Shells.ToArray();
        (bool Convex, bool Torus, bool Concave)? primary = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var senses = (Convex: OppositeUse(shell, site.Top, convexLoop, convexTop),
                Torus: OppositeUse(shell, site.Front, torusLoop, frontJoint),
                Concave: OppositeUse(shell, site.Top, concaveLoop, concaveTop));
            if (!stock.GetRegion(shell.Region).IsVoid)
                primary = senses;
            shells[i] = new BrepShell(shell.Region,
                [.. shell.Faces, new(convexId, senses.Convex), new(torusId, senses.Torus), new(concaveId, senses.Concave)]);
        }
        if (primary is not { } side)
            return false;
        faces.Add(NewFace(convex, convexLoop, side.Convex));
        faces.Add(NewFace(torus, torusLoop, side.Torus));
        faces.Add(NewFace(concave, concaveLoop, side.Concave));

        var radial = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < stock.Edges.Length; i++)
        {
            if (i == convexTop.Index || i == concaveTop.Index || stock.GetAuthoredRadialUses(i) is not { } retained)
                continue;
            var id = new BrepEdgeId(i);
            radial[i] = retained.Select(use => use with
            {
                TrimIndex = FindRolloverTrim(loops[faces[use.Face.Index].Loops[use.LoopIndex].Index], id)
            }).ToArray();
        }
        var made = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
            stock.Regions.ToArray(), radial, tolerance: stock.Tolerance).ReanchorAuthoredRadialUses(token);
        BrepEdgeId[] clipped = [site.ConvexEnd.TopEdge, site.ConvexEnd.BoreEdge, site.ConcaveEnd.TopEdge, site.ConcaveEnd.BoreEdge];
        BrepEdgeId[] newEdges = [convexTop, concaveTop, convexCliff, concaveFront, convexEnd, concaveEnd,
            convexJoint, concaveJoint, cliffJoint, frontJoint, seamExtension];
        if ((made.Faces.Length, made.Edges.Length, made.Vertices.Length) != (12, 29, 19) ||
            !ProvesPlanarLedgeAssemblyTrims(stock, made, clipped, newEdges, tolerance, token) ||
            !made.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !made.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = made;
        added = [convexId, torusId, concaveId];
        return true;

        static Point3d At(SurfaceSplineForm support, bool far, bool side)
        {
            var b = support.ModeledDomain;
            return support.Spline.Evaluate(side ? b.U.Max : b.U.Min, far ? b.V.Max : b.V.Min);
        }

        static BSplineCurve Rail(SurfaceSplineForm support, bool side) =>
            support.Spline.CreateIsoCurveAtU(side ? support.ModeledDomain.U.Max : support.ModeledDomain.U.Min);

        static BSplineCurve End(SurfaceSplineForm support) => support.Spline.CreateIsoCurveAtV(support.ModeledDomain.V.Max);

        BrepVertexId AppendVertex(Point3d point)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point) { Tolerance = tolerance });
            return id;
        }

        BrepEdge Edge(BSplineCurve curve, BrepVertexId from, BrepVertexId to) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), from, to) { Tolerance = tolerance };

        BrepEdgeId AppendEdge(BSplineCurve curve, BrepVertexId from, BrepVertexId to)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(Edge(curve, from, to));
            return id;
        }

        bool Clip(BrepEdgeId id, BrepVertexId from, BrepVertexId to)
        {
            var edge = stock.GetEdge(id);
            if (stock.ClosestPointOnEdge(id, vertices[to.Index].Point, 0) is not { Distance: var gap, EdgeParameter: { } t } ||
                gap > tolerance / 8 || !(edge.Interval.Min < t && t < edge.Interval.Max) ||
                edge.StartVertex != from && edge.EndVertex != from)
                return false;
            var bounded = edge.StartVertex == from ? edge with { StartVertex = to, Interval = new(t, edge.Interval.Max) } :
                edge with { EndVertex = to, Interval = new(edge.Interval.Min, t) };
            edges[id.Index] = bounded.WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
            return true;
        }

        bool Rewrite(BrepFaceId faceId, BrepEdgeId[] replacement)
        {
            token.ThrowIfCancellationRequested();
            var face = faces[faceId.Index];
            var index = face.Loops[0].Index;
            var originals = loops[index].Edges.ToArray().Where(trim => trim.Edge != convexTop && trim.Edge != concaveTop)
                .ToDictionary(trim => trim.Edge);
            if (originals.Count == 0 || replacement.Any(originals.ContainsKey))
                return false;
            var first = originals.Values.First();
            var used = new HashSet<BrepEdgeId>();
            var boundary = new List<BrepTrim>();
            var start = GetEnd(first.Edge, first.IsReversed, end: false);
            var next = first.Edge;
            var reversed = first.IsReversed;
            var pending = originals.Keys.Concat(replacement).ToArray();
            while (used.Add(next))
            {
                var edge = edges[next.Index];
                if (originals.TryGetValue(next, out var prior))
                {
                    if (prior.IsReversed != reversed)
                        return false;
                    var uv = prior.ParameterCurve;
                    if (edge.Interval != stock.GetEdge(next).Interval)
                        uv = new BoundedUvCurve(uv is BoundedUvCurve held ? held.Source : uv, edge.Interval);
                    boundary.Add(new(next, null, reversed, uv));
                }
                else
                    boundary.Add(new(next, null, reversed, OwnerTrim(faceId, next)));
                var current = GetEnd(next, reversed, end: true);
                if (current == start)
                    break;
                if (pending.Where(id => !used.Contains(id) && TouchesBoreLedgeVertex(edges[id.Index], current)).ToArray() is not [var following])
                    return false;
                next = following;
                reversed = edges[next.Index].EndVertex == current;
            }
            if (used.Count != pending.Length || GetEnd(next, reversed, end: true) != start)
                return false;
            loops[index] = new(boundary.ToArray());
            return true;
        }

        BrepVertexId GetEnd(BrepEdgeId id, bool reversed, bool end)
        {
            var edge = edges[id.Index];
            return (end != reversed ? edge.EndVertex : edge.StartVertex)!.Value;
        }

        ICurve3d OwnerTrim(BrepFaceId owner, BrepEdgeId id)
        {
            if (id == frontJoint)
                return geometry.Front.OwnerParameters;
            if (id == cliffJoint)
                return geometry.Cliff.OwnerParameters;
            if (id == seamExtension)
                return owner == site.Front ? proof.FrontParameters : proof.CliffParameters;
            var plane = faces[owner.Index].Plane!;
            var curve = (BSplineCurve)edges[id.Index].Curve;
            var controls = curve.ControlPoints.ToArray().Select(point => EmbedBoreRolloverUv(plane.GetParameters(point))).ToArray();
            return BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
        }

        BrepTrim Linear(BrepEdgeId id, bool reversed, Point2d a, Point2d b)
        {
            var range = edges[id.Index].Interval;
            return new(id, null, reversed, new BSplineCurve2d(1, [a, b], [range.Min, range.Min, range.Max, range.Max]));
        }

        BrepLoop CylinderLoop(SurfaceSplineForm support, BrepEdgeId joint, BrepEdgeId side, BrepEdgeId cap, BrepEdgeId top)
        {
            var b = support.ModeledDomain;
            var otherNear = new Point2d(b.U.Max, b.V.Min);
            var topFar = new Point2d(b.U.Min, b.V.Max);
            return new([Linear(joint, false, b.Min, otherNear), Linear(side, false, otherNear, b.Max),
                Linear(cap, true, topFar, b.Max), Linear(top, true, b.Min, topFar)]);
        }

        BrepLoopId AppendLoop(BrepLoop loop)
        {
            var id = new BrepLoopId(loops.Count);
            loops.Add(loop);
            return id;
        }

        bool OppositeUse(BrepShell shell, BrepFaceId held, BrepLoopId addedLoop, BrepEdgeId id)
        {
            var oldLoop = loops[faces[held.Index].Loops[0].Index];
            var newLoop = loops[addedLoop.Index];
            return !(oldLoop.GetTrim(FindRolloverTrim(oldLoop, id)).IsReversed ^
                newLoop.GetTrim(FindRolloverTrim(newLoop, id)).IsReversed ^
                shell.Faces.ToArray().Single(use => use.Face == held).IsReversed);
        }

        static BrepFace NewFace(SurfaceSplineForm support, BrepLoopId loop, bool reversed) =>
            new(support.Spline, [loop], reversed, modeledDomain: support.ModeledDomain, surfaceLabel: support.Label);
    }

    private static bool ProvesPlanarLedgeAssemblyTrims(Brep stock, Brep made, BrepEdgeId[] clipped,
        BrepEdgeId[] introduced, double tolerance, CancellationToken token)
    {
        foreach (var id in clipped)
        {
            var old = stock.GetEdge(id);
            var retained = made.GetEdge(id);
            if (!ReferenceEquals(retained.Curve, old.Curve) || retained.Tolerance != old.Tolerance ||
                !(old.Interval.Min <= retained.Interval.Min && retained.Interval.Max <= old.Interval.Max) ||
                (old.Interval.Min == retained.Interval.Min) == (old.Interval.Max == retained.Interval.Max))
                return false;
            var allowance = Math.Min(tolerance, old.Tolerance > 0 ? old.Tolerance : stock.Tolerance);
            if (!(allowance > 0) || !Prove(id, allowance, clippedSource: true))
                return false;
        }
        return introduced.All(id => Prove(id, tolerance, clippedSource: false));

        bool Prove(BrepEdgeId id, double allowance, bool clippedSource)
        {
            token.ThrowIfCancellationRequested();
            var range = made.GetEdge(id).Interval;
            var uses = made.GetRadialEdgeUses(id);
            if (uses is not [var first, var second] || first.Face == second.Face ||
                !made.TryBoundEdgeTrimGap(id, allowance, out _, token))
                return false;
            return InOwner(first) && InOwner(second);

            bool InOwner(BrepEdgeUseReference use)
            {
                var face = made.GetFace(use.Face);
                var trim = made.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (!range.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                    BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, range) is not { } uv ||
                    !BoreRolloverUvsInside(uv, face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds))
                    return false;
                if (use.Face.Index < stock.Faces.Length &&
                    !ReferenceEquals(face.Plane, stock.GetFace(use.Face).Plane))
                    return false;
                if (!clippedSource)
                    return true;

                var owner = stock.GetFace(use.Face);
                var oldLoop = stock.GetLoop(owner.Loops[0]);
                var old = oldLoop.GetTrim(FindRolloverTrim(oldLoop, id));
                var source = old.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : old.ParameterCurve;
                return trim.IsReversed == old.IsReversed && trim.ParameterCurve is BoundedUvCurve kept &&
                    ReferenceEquals(kept.Source, source);
            }
        }
    }
}
