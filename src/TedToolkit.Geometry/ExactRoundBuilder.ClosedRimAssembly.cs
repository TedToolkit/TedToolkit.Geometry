// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Closes the two trimmed halves at one closed-turn mitre and one ordinary transverse rib.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryAssembleClosedRimRound(Brep stock, PreparedClosedRimMitre prepared,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] roundFaces, CancellationToken cancellationToken = default)
    {
        rounded = null;
        roundFaces = [];
        cancellationToken.ThrowIfCancellationRequested();
        if ((stock.Faces.Length, stock.Loops.Length, stock.Edges.Length, stock.Vertices.Length, stock.Shells.Length) !=
            (3, 3, 3, 2, 2) || !stock.IsManifoldSolid || stock.GetMaterialCensus() != (1, 0) ||
            !(prepared.ProofBudget > 0 && prepared.ProofBudget <= stock.Tolerance))
            return false;
        try
        {
            if (!TryReadClosedRimShell(stock, prepared, out var retained) ||
                !TryBuildClosedRimRails(stock, prepared, retained.WallStart, retained.WallEnd,
                    cancellationToken, out var rails))
                return false;

            var capTip = new BrepVertexId(2);
            var capMid = new BrepVertexId(3);
            var wallMid = new BrepVertexId(4);
            var tip = retained.Tip;
            var vertices = new BrepVertex[5];
            stock.Vertices.CopyTo(vertices);
            vertices[tip.Index] = vertices[tip.Index] with { Point = prepared.SeamPoint };
            vertices[capTip.Index] = new(rails.CapTip);
            vertices[capMid.Index] = new(rails.CapMid);
            vertices[wallMid.Index] = new(rails.WallMid);

            var wa = prepared.Rim;
            var wb = new BrepEdgeId(3);
            var ca = new BrepEdgeId(4);
            var cb = new BrepEdgeId(5);
            var mitre = new BrepEdgeId(6);
            var rib = new BrepEdgeId(7);
            var edges = new BrepEdge[8];
            stock.Edges.CopyTo(edges);
            edges[wa.Index] = NewEdge(rails.FirstWall.Curve, tip, wallMid);
            edges[wb.Index] = NewEdge(rails.SecondWall.Curve, wallMid, tip);
            edges[ca.Index] = NewEdge(rails.FirstCap.Curve, capTip, capMid);
            edges[cb.Index] = NewEdge(rails.SecondCap.Curve, capMid, capTip);
            edges[mitre.Index] = NewEdge(prepared.Mitre.Curve, capTip, tip);
            edges[rib.Index] = NewEdge(rails.Rib, capMid, wallMid);
            edges[prepared.Seam.Index] = retained.Seam;

            var loops = new BrepLoop[5];
            stock.Loops.CopyTo(loops);
            var wallTrims = new List<BrepEdgeUse>(5);
            foreach (var occurrence in retained.OriginalWall)
            {
                if (occurrence.Edge == prepared.Rim)
                    AddPair(wallTrims, wa, wb, rails.FirstWall.StockTrim, rails.SecondWall.StockTrim, occurrence.IsReversed);
                else if (occurrence.Edge == prepared.Seam)
                    wallTrims.Add(occurrence with
                    {
                        ParameterCurve = occurrence.IsReversed ? retained.SeamUpper : retained.SeamLower,
                    });
                else
                    wallTrims.Add(occurrence);
            }
            loops[retained.WallLoop.Index] = new(wallTrims.ToArray());

            var capTrims = new List<BrepEdgeUse>(2);
            AddPair(capTrims, ca, cb, rails.FirstCap.StockTrim, rails.SecondCap.StockTrim, retained.CapReversed);
            loops[retained.CapLoop.Index] = new(capTrims.ToArray());

            BrepEdgeUse[] first =
            [
                Use(ca, capTip, rails.FirstCap.RoundTrim), Use(rib, capMid, rails.RibTrim),
                Use(wa, wallMid, rails.FirstWall.RoundTrim), Use(mitre, tip, prepared.Mitre.FirstTrim),
            ];
            BrepEdgeUse[] second =
            [
                Use(cb, capMid, rails.SecondCap.RoundTrim), Use(mitre, capTip, prepared.Mitre.SecondTrim),
                Use(wb, tip, rails.SecondWall.RoundTrim), Use(rib, wallMid, rails.RibTrim),
            ];
            if (!rails.CapIsFirst)
            {
                ReverseCycle(first);
                ReverseCycle(second);
            }
            loops[3] = new(first);
            loops[4] = new(second);

            var faces = new BrepFace[5];
            stock.Faces.CopyTo(faces);
            if (!stock.TryReadRadialFaceSides(prepared.Wall, prepared.Cap, out _, out var materialCap, requireMaterial: true))
                return false;
            var capDirection = Array.Find(first, use => use.Edge == ca);
            var reverse = !(retained.CapReversed ^ materialCap.IsReversed ^ capDirection.IsReversed);
            faces[3] = new BrepFace(prepared.Form.NurbsForm, [new(3)], reverse)
                .WithPreparedProceduralBlend(prepared.Form).WithTolerance(prepared.ProofBudget);
            faces[4] = new BrepFace(prepared.Form.NurbsForm, [new(4)], reverse)
                .WithPreparedProceduralBlend(prepared.Form).WithTolerance(prepared.ProofBudget);

            if (!TrySetClosedRimVertexZones(vertices, edges, loops, faces, tip, retained.BottomVertex, prepared.ProofBudget))
                return false;

            var shells = stock.Shells.ToArray();
            for (var i = 0; i < shells.Length; i++)
            {
                var shell = shells[i];
                var side = stock.GetRegion(shell.Region).IsExterior ? !reverse : reverse;
                BrepFaceUse[] uses = [.. shell.Faces, new(new(3), side), new(new(4), side)];
                if (!HavePairedClosedRimDirections(uses, faces, loops, edges.Length))
                    return false;
                shells[i] = new(shell.Region, uses);
            }

            // Bottom rim and shortened seam retain the ordered source radial occurrences.
            // Only the trim index of a retained occurrence can shift in the edited wall loop.
            var radials = new BrepEdgeUseReference[]?[edges.Length];
            foreach (var id in new[] { retained.BottomRim, prepared.Seam })
            {
                var old = stock.GetRadialEdgeUses(id).ToArray();
                if (old.Length != 2)
                    return false;
                var remapped = new BrepEdgeUseReference[old.Length];
                for (var i = 0; i < old.Length; i++)
                {
                    var occurrence = old[i];
                    var boundary = loops[faces[occurrence.Face.Index].Loops[occurrence.LoopIndex].Index];
                    var at = -1;
                    for (var j = 0; j < boundary.TrimCount; j++)
                    {
                        var use = boundary.GetTrim(j);
                        if (use.Edge != id || occurrence.IsUpper != use.IsReversed)
                            continue;
                        if (at >= 0)
                            return false;
                        at = j;
                    }
                    if (at < 0)
                        return false;
                    remapped[i] = occurrence with { TrimIndex = at };
                }
                radials[id.Index] = remapped;
            }

            var candidate = new Brep(vertices, edges, loops, faces, shells, stock.Regions.ToArray(),
                radials, tolerance: stock.Tolerance);
            if (candidate.GetFaceLoopUvOrientation(new(3), new(3), cancellationToken) != BrepLoopOrientation.Counterclockwise ||
                candidate.GetFaceLoopUvOrientation(new(4), new(4), cancellationToken) != BrepLoopOrientation.Counterclockwise ||
                !candidate.IsManifoldSolid)
                return false;
            for (var i = 0; i < edges.Length; i++)
            {
                // Its two source pcurves, direction, surface carriers, range and vertex are held exactly.
                if (i != retained.BottomRim.Index &&
                    !candidate.TryBoundEdgeTrimGap(new(i), prepared.ProofBudget, out _, cancellationToken))
                    return false;
            }
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;
            rounded = candidate;
            roundFaces = [new(3), new(4)];
            return true;

            BrepEdge NewEdge(BSplineCurve curve, BrepVertexId from, BrepVertexId to) =>
                new(curve, new(curve.DomainStart, curve.DomainEnd), from, to) { Tolerance = prepared.ProofBudget };

            BrepEdgeUse Use(BrepEdgeId id, BrepVertexId from, ICurve3d uv)
            {
                var edge = edges[id.Index];
                if ((from != edge.StartVertex && from != edge.EndVertex) ||
                    !edge.Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd))
                    throw new ArgumentException("The closed-rim use does not share its spatial edge clock.");
                return new(id, from == edge.EndVertex, uv);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private sealed record ClosedRimShell(BrepLoopId WallLoop, BrepLoopId CapLoop, BrepEdgeId BottomRim,
        BrepVertexId Tip, BrepVertexId BottomVertex, BrepEdgeUse[] OriginalWall, bool CapReversed, BrepEdge Seam,
        BSplineCurve2d SeamUpper, BSplineCurve2d SeamLower, Point2d WallStart, Point2d WallEnd);

    private static bool TryReadClosedRimShell(Brep stock, PreparedClosedRimMitre prepared,
        [NotNullWhen(true)] out ClosedRimShell? retained)
    {
        retained = null;
        var rim = stock.GetEdge(prepared.Rim);
        if (rim.StartVertex is not { } tip || rim.EndVertex != tip || rim.MassAttribute is not null ||
            stock.GetVertex(tip).MassAttribute is not null || prepared.Rim == prepared.Seam ||
            prepared.Wall == prepared.Cap ||
            stock.GetFace(prepared.Wall).Loops is not [var wallLoop] ||
            stock.GetFace(prepared.Cap).Loops is not [var capLoop] || capLoop == wallLoop ||
            stock.GetLoop(capLoop).Edges is not [var cap] || cap.Edge != prepared.Rim)
            return false;
        BrepFaceId bottom = new(3 - prepared.Wall.Index - prepared.Cap.Index);
        if (stock.GetFace(bottom).Loops is not [var bottomLoop] || bottomLoop == wallLoop || bottomLoop == capLoop ||
            stock.GetLoop(bottomLoop).Edges is not [var bottomTrim] ||
            bottomTrim.Edge == prepared.Seam || bottomTrim.Edge == prepared.Rim)
            return false;
        var bottomEdge = stock.GetEdge(bottomTrim.Edge);
        if (bottomEdge.StartVertex is not { } bottomVertex || bottomEdge.EndVertex != bottomVertex || bottomVertex == tip ||
            !bottomEdge.Interval.HasSameBounds(bottomTrim.ParameterCurve.DomainStart, bottomTrim.ParameterCurve.DomainEnd))
            return false;

        var original = stock.GetLoop(wallLoop);
        if (original.Edges.Length != 4 || original.TrimCount != 4 ||
            stock.GetLoop(capLoop).TrimCount != 1 || stock.GetLoop(bottomLoop).TrimCount != 1)
            return false;
        var current = original.Edges.ToArray();
        var wallRim = current.Where(use => use.Edge == prepared.Rim).ToArray();
        var wallBottom = current.Where(use => use.Edge == bottomTrim.Edge).ToArray();
        var seamSides = current.Where(use => use.Edge == prepared.Seam).ToArray();
        if (wallRim is not [var guide] || wallBottom is not [var heldBottom] ||
            !bottomEdge.Interval.HasSameBounds(heldBottom.ParameterCurve.DomainStart, heldBottom.ParameterCurve.DomainEnd) ||
            seamSides is not [var first, var second] || first.IsReversed == second.IsReversed ||
            !IsAffineClosedRimUv(guide.ParameterCurve) ||
            !IsAffineClosedRimUv(first.ParameterCurve) || !IsAffineClosedRimUv(second.ParameterCurve))
            return false;
        foreach (var shell in stock.Shells)
            if (shell.Faces.Length != 3 || shell.AuthoredFaces.Length != 3 || !shell.WireEdges.IsEmpty || shell.Vertex.HasValue)
                return false;

        var seam = stock.GetEdge(prepared.Seam);
        var originalRange = seam.Interval;
        if (!IsAffineClosedRimSeam(seam) || seam.MassAttribute is not null ||
            !(prepared.SeamParameter > originalRange.Min && prepared.SeamParameter < originalRange.Max) ||
            seam.Curve.Evaluate(prepared.SeamParameter) != prepared.SeamPoint)
            return false;
        var tipAtStart = seam.StartVertex == tip && seam.EndVertex == bottomVertex;
        if (!tipAtStart && (seam.EndVertex != tip || seam.StartVertex != bottomVertex))
            return false;
        var range = tipAtStart
            ? new ParameterInterval(prepared.SeamParameter, originalRange.Max)
            : new ParameterInterval(originalRange.Min, prepared.SeamParameter);
        var shortened = (seam with { Interval = range }).WithNativeCarrier(seam.IsNativeBareLine, seam.NativeLineBasis);
        var a = Clip(first.ParameterCurve);
        var b = Clip(second.ParameterCurve);
        var contactA = a.Evaluate(prepared.SeamParameter);
        var contactB = b.Evaluate(prepared.SeamParameter);
        var profileIsU = stock.GetFace(prepared.Wall).Surface.DegreeU == 3;
        var sourceStart = Read(guide.ParameterCurve, 0);
        var sourceEnd = Read(guide.ParameterCurve, 1);
        var startProfile = Profile(sourceStart);
        var endProfile = Profile(sourceEnd);
        var startsAtA = Profile(contactA) == startProfile && Profile(contactB) == endProfile;
        if (startProfile == endProfile ||
            (!startsAtA && (Profile(contactB) != startProfile || Profile(contactA) != endProfile)) ||
            Sweep(contactA) != Sweep(contactB) || Sweep(sourceStart) != Sweep(sourceEnd) ||
            Sweep(contactA) == Sweep(sourceStart))
            return false;
        retained = new(wallLoop, capLoop, bottomTrim.Edge, tip, bottomVertex, current, cap.IsReversed, shortened,
            first.IsReversed ? a : b, first.IsReversed ? b : a, startsAtA ? contactA : contactB, startsAtA ? contactB : contactA);
        return true;

        BSplineCurve2d Clip(ICurve3d uv) =>
            ClosedRimLinearUv(range, Read(uv, (range.Min - originalRange.Min) / originalRange.Length),
                Read(uv, range.Max == originalRange.Max ? 1 : (range.Max - originalRange.Min) / originalRange.Length));
        double Profile(Point2d p) => profileIsU ? p.X : p.Y;
        double Sweep(Point2d p) => profileIsU ? p.Y : p.X;

        static Point2d Read(ICurve3d curve, double fraction)
        {
            var u = double.Lerp(curve.DomainStart, curve.DomainEnd, fraction);
            var p = curve.Evaluate(u, fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            return new(p.X, p.Y);
        }
    }

    private static bool IsAffineClosedRimUv(ICurve3d curve) => curve is LineSegment3d ||
        curve is BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true } ||
        curve is BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 };

    private static void AddPair(List<BrepEdgeUse> path, BrepEdgeId first, BrepEdgeId second, ICurve3d uvFirst,
        ICurve3d uvSecond, bool reverse)
    {
        if (reverse)
        {
            path.Add(new(second, true, uvSecond));
            path.Add(new(first, true, uvFirst));
        }
        else
        {
            path.Add(new(first, false, uvFirst));
            path.Add(new(second, false, uvSecond));
        }
    }

    private static void ReverseCycle(BrepEdgeUse[] cycle)
    {
        Array.Reverse(cycle);
        for (var i = 0; i < cycle.Length; i++)
            cycle[i] = cycle[i] with { IsReversed = !cycle[i].IsReversed };
    }

    private static bool HavePairedClosedRimDirections(BrepFaceUse[] uses, BrepFace[] faces, BrepLoop[] loops, int edgeCount)
    {
        Span<int> occurrences = stackalloc int[edgeCount];
        Span<int> winding = stackalloc int[edgeCount];
        occurrences.Clear();
        winding.Clear();
        foreach (var side in uses)
            foreach (var loop in faces[side.Face.Index].Loops)
                foreach (var trim in loops[loop.Index].Edges)
                {
                    occurrences[trim.Edge.Index]++;
                    winding[trim.Edge.Index] += trim.IsReversed == side.IsReversed ? 1 : -1;
                }
        for (var i = 0; i < edgeCount; i++)
            if (occurrences[i] != 2 || winding[i] != 0)
                return false;
        return true;
    }

    private static bool TrySetClosedRimVertexZones(BrepVertex[] vertices, BrepEdge[] edges, BrepLoop[] loops,
        BrepFace[] faces, BrepVertexId moved, BrepVertexId unchanged, double budget)
    {
        for (var i = 0; i < vertices.Length; i++)
        {
            if (i == unchanged.Index)
                continue;
            var id = new BrepVertexId(i);
            var vertex = vertices[i];
            var point = new RoundedVector3d(vertex.Point);
            var gap = 0d;
            foreach (var owner in faces)
                foreach (var loop in owner.Loops)
                    foreach (var use in loops[loop.Index].Edges)
                    {
                        var edge = edges[use.Edge.Index];
                        var start = edge.StartVertex == id;
                        if (!start && edge.EndVertex != id)
                            continue;
                        var t = start ? edge.Interval.Min : edge.Interval.Max;
                        var side = start ? SplineKnotSide.Right : SplineKnotSide.Left;
                        var uv = use.ParameterCurve.Evaluate(t, side);
                        var domain = owner.Surface.ActiveSurfaceBounds;
                        if (!domain.Contains(new Point2d(uv.X, uv.Y)))
                            return false;
                        var p = owner.Surface.Evaluate(uv.X, uv.Y);
                        gap = Math.Max(gap, (point - new RoundedVector3d(p)).Length().High);
                        if (owner.ProceduralBlend is { } blend)
                            gap = Math.Max(gap, (point - new RoundedVector3d(blend.Evaluate(uv.X, uv.Y))).Length().High);
                        gap = Math.Max(gap, (point - new RoundedVector3d(edge.Curve.Evaluate(t, side))).Length().High);
                        if (owner.Plane is { } plane)
                        {
                            if (!plane.TryDropPoint(vertex.Point, out var foot, domain))
                                return false;
                            gap = Math.Max(gap, (point - new RoundedVector3d(foot.Point)).Length().High);
                        }
                    }
            var zone = gap > 0 ? Math.BitIncrement(2 * gap) : 0;
            if (!(zone <= budget))
                return false;
            vertices[i] = vertex with { Tolerance = id == moved ? Math.Max(vertex.Tolerance, zone) : zone };
        }
        return true;
    }
}
