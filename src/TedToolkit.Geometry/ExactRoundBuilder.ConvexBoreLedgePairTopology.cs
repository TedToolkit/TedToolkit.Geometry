// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the split End and local ledge roll-over splice in SolidCore.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryAssembleBoreLedgeSecond(Brep first, BoreLedgePairSite site, ConvexBoreLedgeRound pass,
        BoreLedgeSecondGeometry prepared, double limit, CancellationToken token, [NotNullWhen(true)] out Brep? result,
        out BrepFaceId[] added)
    {
        result = null;
        added = [];
        token.ThrowIfCancellationRequested();
        var reach = limit / 10;
        var p = first.GetEdge(pass.TopRail).StartVertex!.Value;
        var q = first.GetEdge(pass.BoreRail).StartVertex!.Value;
        var far = site.FarCorner;
        var w = site.Corner;
        var capUpright = site.FarFront;
        var capTop = site.FarTop;
        var frontCliff = site.FrontCliff;
        var farCap = site.FarCap;
        var rollFace = new BrepFaceId(first.Faces.Length);
        var straightFace = new BrepFaceId(first.Faces.Length + 1);
        var (torus, straight, cylinderSection, planeSection, seam) = prepared;
        var domain = torus.ModeledDomain;
        var surf = torus.Spline;
        var joint = surf.CreateIsoCurveAtU(domain.U.Min);
        var pPoint = joint.ControlPoints[0];
        var roofJoint = joint.ControlPoints[^1];
        var qPoint = cylinderSection.Curve.ControlPoints[0];
        var splitPoint = seam.Curve.ControlPoints[^1];
        var crestPoint = planeSection.Curve.ControlPoints[^1];
        var straightDomain = straight.Surface.ActiveSurfaceBounds;
        var nearStraight = straight.Surface.CreateIsoCurveAtU(straightDomain.U.Min);
        var farStraight = straight.Surface.CreateIsoCurveAtU(straightDomain.U.Max);
        if (!NearBoreRollover(nearStraight.ControlPoints[0], pPoint, reach) ||
            !NearBoreRollover(nearStraight.ControlPoints[^1], roofJoint, reach))
            return false;

        var split = new BrepVertexId(first.Vertices.Length);
        var crest = new BrepVertexId(split.Index + 1);
        var sharedTop = new BrepVertexId(split.Index + 2);
        var farFront = new BrepVertexId(split.Index + 3);
        var vertices = first.Vertices.ToArray().Concat(new[] { Vertex(splitPoint), Vertex(crestPoint), Vertex(roofJoint),
            Vertex(farStraight.ControlPoints[^1]) }).ToArray();
        vertices[p.Index] = Vertex(pPoint);
        vertices[q.Index] = Vertex(qPoint);
        vertices[far.Index] = Vertex(farStraight.ControlPoints[0]);

        var straightFront = new BrepEdgeId(first.Edges.Length);
        var straightEnd = new BrepEdgeId(straightFront.Index + 1);
        var common = new BrepEdgeId(straightFront.Index + 2);
        var curvedCliff = new BrepEdgeId(straightFront.Index + 3);
        var planarCliff = new BrepEdgeId(straightFront.Index + 4);
        var capSeam = new BrepEdgeId(straightFront.Index + 5);
        var edges = new BrepEdge[first.Edges.Length + 6];
        first.Edges.CopyTo(edges);
        var uConvex = Restrict(pass.TopRail, p, p);
        var uBore = Restrict(pass.BoreRail, q, q);
        Restrict(capTop, far, far);
        Restrict(capUpright, far, farFront);
        Restrict(frontCliff, w, crest);
        if (Math.Abs(uConvex - uBore) > reach)
            return false;
        var convexOutline = first.GetFace(pass.Round).Surface.CreateIsoCurveAtU(uConvex);
        if (!NearBoreRollover(convexOutline.ControlPoints[0], pPoint, reach) ||
            !NearBoreRollover(convexOutline.ControlPoints[^1], qPoint, reach) ||
            !BoreLedgeSecondClears(first, site, pass, prepared, uConvex, limit, token))
            return false;

        var rimAngle = Uv(planeSection.First.ControlPoints[^1]);
        var roof = surf.CreateIsoCurveAtV(domain.V.Max, new(domain.U.Min, rimAngle.X));
        if (!NearBoreRollover(roof.ControlPoints[0], roofJoint, reach) || !NearBoreRollover(roof.ControlPoints[^1], crestPoint, reach))
            return false;
        edges[pass.EndRib.Index] = New(convexOutline, p, q);
        edges[pass.CliffArc.Index] = New(roof, sharedTop, crest);
        edges[pass.Remainder.Index] = New(straight.Surface.CreateIsoCurveAtV(straightDomain.V.Min), p, far);
        edges[straightFront.Index] = New(straight.Surface.CreateIsoCurveAtV(straightDomain.V.Max), sharedTop, farFront);
        edges[straightEnd.Index] = New(farStraight, far, farFront);
        edges[common.Index] = New(joint, p, sharedTop);
        edges[curvedCliff.Index] = New(cylinderSection.Curve, q, split);
        edges[planarCliff.Index] = New(planeSection.Curve, split, crest);
        edges[capSeam.Index] = New(seam.Curve, w, split);

        var torusCurves = new Dictionary<BrepEdgeId, ICurve3d>
        {
            [pass.EndRib] = ConvexChart(),
            [curvedCliff] = cylinderSection.First,
            [planarCliff] = planeSection.First,
            [pass.CliffArc] = Linear(pass.CliffArc, new(domain.U.Min, domain.V.Max), new(rimAngle.X, domain.V.Max)),
            [common] = Linear(common, domain.Min, new(domain.U.Min, domain.V.Max)),
        };

        var convexDomain = first.GetFace(pass.Round).Surface.ActiveSurfaceBounds;
        var loops = new BrepLoop[first.Loops.Length + 2];
        first.Loops.CopyTo(loops);
        var heldLoops = new Dictionary<BrepFaceId, BrepLoop>(6);
        Rewrite(pass.Round, (trim, id) => id == pass.EndRib
            ? [Bound(id, trim.IsReversed, Linear(id, new(uConvex, convexDomain.V.Min), new(uConvex, convexDomain.V.Max)))]
            : [Shorten(trim, id)]);
        Rewrite(pass.Bore, (trim, id) => id == pass.CliffArc
            ? StartsAt(trim, id, w)
                ? [Bound(capSeam, false, seam.First), Bound(curvedCliff, true, cylinderSection.Second)]
                : [Bound(curvedCliff, false, cylinderSection.Second), Bound(capSeam, true, seam.First)]
            : [Shorten(trim, id)]);
        Rewrite(pass.Cliff, (trim, id) => id == frontCliff
            ? StartsAt(trim, id, w)
                ? [Bound(capSeam, false, seam.Second), Bound(planarCliff, false, planeSection.Second), Shorten(trim, id)]
                : [Shorten(trim, id), Bound(planarCliff, true, planeSection.Second), Bound(capSeam, true, seam.Second)]
            : [trim]);
        Rewrite(pass.Front, (trim, id) => id == pass.CliffArc ? [Planar(pass.Front, pass.CliffArc, StartsAt(trim, id, w))] :
            id == pass.EndRib ? [] : id == pass.Remainder ? [Planar(pass.Front, straightFront, !StartsAt(trim, id, p))] : [Shorten(trim, id)]);
        Rewrite(pass.Top, (trim, id) => id == pass.Remainder ? [Planar(pass.Top, id, !StartsAt(trim, id, p))] : [Shorten(trim, id)]);
        Rewrite(farCap, (trim, id) => id != capTop ? [Shorten(trim, id)] :
            StartsAt(trim, id, far) ? [Planar(farCap, straightEnd, true), Shorten(trim, id)] :
                [Shorten(trim, id), Planar(farCap, straightEnd, false)]);

        var torusLoop = new BrepLoopId(first.Loops.Length);
        var straightLoop = new BrepLoopId(first.Loops.Length + 1);
        loops[torusLoop.Index] = new BrepLoop([TorusTrim(pass.EndRib, false), TorusTrim(curvedCliff, false),
            TorusTrim(planarCliff, false), TorusTrim(pass.CliffArc, true), TorusTrim(common, true)]);
        var bottomStart = straightDomain.Min;
        var bottomEnd = new Point2d(straightDomain.U.Max, straightDomain.V.Min);
        var frontEnd = straightDomain.Max;
        var frontStart = new Point2d(straightDomain.U.Min, straightDomain.V.Max);
        loops[straightLoop.Index] = new BrepLoop([Bound(pass.Remainder, false, Linear(pass.Remainder, bottomStart, bottomEnd)),
            Bound(straightEnd, false, Linear(straightEnd, bottomEnd, frontEnd)),
            Bound(straightFront, true, Linear(straightFront, frontStart, frontEnd)), Bound(common, true, Linear(common, bottomStart, frontStart))]);

        var shells = first.Shells.ToArray();
        bool? rollPrimary = null, straightPrimary = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var rollSide = new[] { CloseSide(shell, pass.Round, pass.EndRib, false), CloseSide(shell, pass.Bore, curvedCliff, false),
                CloseSide(shell, pass.Cliff, planarCliff, false), CloseSide(shell, pass.Front, pass.CliffArc, true) }.Distinct().Single();
            var straightSide = new[] { CloseSide(shell, pass.Top, pass.Remainder, false), CloseSide(shell, pass.Front, straightFront, true),
                CloseSide(shell, farCap, straightEnd, false) }.Distinct().Single();
            if (rollSide == straightSide)
                return false;
            if (!first.GetRegion(shell.Region).IsVoid)
                (rollPrimary, straightPrimary) = (rollSide, straightSide);
            shells[i] = new BrepShell(shell.Region, [.. shell.Faces, new(rollFace, rollSide), new(straightFace, straightSide)]);
        }
        if (rollPrimary is not { } rollSense || straightPrimary is not { } straightSense)
            return false;

        var faces = new BrepFace[first.Faces.Length + 2];
        first.Faces.CopyTo(faces);
        faces[rollFace.Index] = new BrepFace(surf, [torusLoop], rollSense, modeledDomain: domain, surfaceLabel: torus.Label);
        faces[straightFace.Index] = new BrepFace(straight.Surface, [straightLoop], straightSense,
            surfaceLabel: new CylinderFaceLabel(straight.Cylinder.Frame, straight.Cylinder.Radius));
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var index = 0; index < first.Edges.Length; index++)
        {
            var id = new BrepEdgeId(index);
            if (id == pass.EndRib || id == pass.CliffArc || id == pass.Remainder || first.GetAuthoredRadialUses(index) is not { } old)
                continue;
            radial[index] = old.Select(use => heldLoops.TryGetValue(use.Face, out var loop)
                ? use with { TrimIndex = FindRolloverTrim(loop, id) } : use).ToArray();
        }
        var final = new Brep(vertices, edges, loops, faces, shells, first.Regions.ToArray(), radial, tolerance: first.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!final.IsManifoldSolid || final.GetMaterialCensus() != (1, 0) ||
            !HasBoreLedgePair(final, capSeam, pass.Cliff, pass.Bore) || !HoldsBoreLedgeSeam(first, final, site.Seam) ||
            !HasUniqueBoreLedgeSplit(final, capSeam, w, split) ||
            !BoreLedgeEditedTrimsClear(first, final, site, pass, straightFront, straightEnd, curvedCliff, planarCliff, capSeam, limit, token) ||
            !final.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !final.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in new[] { pass.TopRail, pass.BoreRail, pass.EndRib, pass.CliffArc, pass.Remainder, straightFront, straightEnd,
            common, curvedCliff, planarCliff, capSeam, capTop, capUpright, frontCliff })
        {
            token.ThrowIfCancellationRequested();
            var within = id == capTop || id == capUpright || id == frontCliff ? first.Tolerance : limit;
            if (!final.TryBoundEdgeTrimGap(id, within, out _, token))
                return false;
        }
        result = final;
        added = [rollFace, straightFace];
        return true;

        double Restrict(BrepEdgeId id, BrepVertexId from, BrepVertexId to)
        {
            var edge = first.GetEdge(id);
            if (first.ClosestPointOnEdge(id, vertices[to.Index].Point, 0) is not { Distance: var gap, EdgeParameter: { } t } ||
                gap > reach || !(edge.Interval.Min < t && t < edge.Interval.Max) || edge.StartVertex != from && edge.EndVertex != from)
                throw new ArithmeticException("A retained edge could not keep its clock at the new ledge contact.");
            var heldEdge = edge.StartVertex == from ? edge with { StartVertex = to, Interval = new(t, edge.Interval.Max) } :
                edge with { EndVertex = to, Interval = new(edge.Interval.Min, t) };
            edges[id.Index] = heldEdge.WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
            return t;
        }

        BSplineCurve ConvexChart()
        {
            const int count = 32;
            var range = edges[pass.EndRib.Index].Interval;
            var rows = Enumerable.Range(0, 3 * count + 1).Select(i => EmbedBoreRolloverUv(ReadBoreRolloverTorusUv(torus,
                convexOutline.Evaluate(range.Evaluate(i / (3d * count))), reach))).ToArray();
            for (var i = 0; i < rows.Length; i++)
                rows[i] = rows[i] with { Y = domain.V.Min };
            var needQ = cylinderSection.First.ControlPoints[0];
            if (rows[^1].OffsetFrom(needQ).Length > reach)
                throw new ArithmeticException("The two inner torus trims must share the same chart station.");
            rows[0] = EmbedBoreRolloverUv(domain.Min);
            rows[^1] = needQ;
            var uv = FitBoreRolloverCubics(rows, count).Reparameterize(range);
            if (!ProvesBoreRolloverLift(convexOutline, uv, surf, limit, token))
                throw new ArithmeticException("The complete inner torus lift did not certify.");
            return uv;
        }

        void Rewrite(BrepFaceId face, Func<BrepTrim, BrepEdgeId, BrepTrim[]> replace)
        {
            var boundary = first.GetFace(face).Loops[0];
            var from = first.GetLoop(boundary);
            loops[boundary.Index] = new BrepLoop(Enumerable.Range(0, from.TrimCount).Select(from.GetTrim)
                .SelectMany(trim => replace(trim, trim.Edge!.Value)).ToArray());
            heldLoops.Add(face, loops[boundary.Index]);
        }

        BrepTrim Shorten(BrepTrim trim, BrepEdgeId id)
        {
            if (id != pass.TopRail && id != pass.BoreRail && id != capUpright && id != capTop && id != frontCliff)
                return trim;
            var curve = trim.ParameterCurve is BoundedUvCurve old ? old.Source : trim.ParameterCurve;
            return trim with { ParameterCurve = new BoundedUvCurve(curve, edges[id.Index].Interval) };
        }

        bool StartsAt(BrepTrim trim, BrepEdgeId id, BrepVertexId vertex) =>
            (trim.IsReversed ? first.GetEdge(id).EndVertex : first.GetEdge(id).StartVertex) == vertex;

        BrepTrim Planar(BrepFaceId face, BrepEdgeId id, bool reversed)
        {
            if (!AffineSurfaceChart.TryCreate(first.GetFace(face).Surface, out var chart) || edges[id.Index].Curve is not BSplineCurve curve)
                throw new ArithmeticException("The detached section requires an exact affine chart.");
            var controls = curve.ControlPoints.ToArray().Select(point => EmbedBoreRolloverUv(chart.ParametersOf(point))).ToArray();
            return Bound(id, reversed, BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights));
        }

        BSplineCurve2d Linear(BrepEdgeId id, Point2d a, Point2d b)
        {
            var range = edges[id.Index].Interval;
            return new(1, [a, b], [range.Min, range.Min, range.Max, range.Max]);
        }

        BrepTrim TorusTrim(BrepEdgeId id, bool reversed) => Bound(id, reversed, torusCurves[id]);

        bool CloseSide(BrepShell shell, BrepFaceId face, BrepEdgeId id, bool newReversed)
        {
            var loop = heldLoops[face];
            var old = loop.GetTrim(FindRolloverTrim(loop, id));
            var use = shell.Faces.ToArray().Single(use => use.Face == face);
            return !(old.IsReversed ^ use.IsReversed ^ newReversed);
        }

        BrepEdge New(BSplineCurve curve, BrepVertexId from, BrepVertexId to) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), from, to) { Tolerance = limit };

        BrepVertex Vertex(Point3d point) => new(point) { Tolerance = limit };
    }

    private static bool HasUniqueBoreLedgeSplit(Brep body, BrepEdgeId capSeam, BrepVertexId w, BrepVertexId split)
    {
        var edge = body.GetEdge(capSeam);
        if (edge.StartVertex != w || edge.EndVertex != split)
            return false;
        var seamCount = 0;
        var splitValence = 0;
        foreach (var item in body.Edges)
        {
            if (TouchesBoreLedgeVertex(item, split))
            {
                splitValence++;
                if (TouchesBoreLedgeVertex(item, w))
                    seamCount++;
            }
        }
        return seamCount == 1 && splitValence == 3;
    }

    private static bool HoldsBoreLedgeSeam(Brep before, Brep after, BrepEdgeId id)
    {
        var old = before.GetEdge(id);
        var next = after.GetEdge(id);
        var uses = after.GetRadialEdgeUses(id).ToArray();
        return old == next && old.Tolerance == next.Tolerance && ReferenceEquals(old.Curve, next.Curve) &&
            before.GetVertex(old.StartVertex!.Value) == after.GetVertex(next.StartVertex!.Value) &&
            before.GetVertex(old.EndVertex!.Value) == after.GetVertex(next.EndVertex!.Value) &&
            before.GetRadialEdgeUses(id).ToArray().All(use => uses.Any(newUse => newUse.Face == use.Face &&
                newUse.LoopIndex == use.LoopIndex && newUse.IsUpper == use.IsUpper &&
                ReferenceEquals(Trim(before, use), Trim(after, newUse))));

        static ICurve3d Trim(Brep body, BrepEdgeUseReference use) =>
            body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
    }

    private static Point2d Uv(Point3d point) => new(point.X, point.Y);
    private static BrepTrim Bound(BrepEdgeId id, bool reversed, ICurve3d trim) => new(id, null, reversed, trim);
}
