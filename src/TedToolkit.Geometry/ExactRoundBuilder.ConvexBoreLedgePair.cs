// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the equal-radius ledge roll-over in blend_corner/rollover.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record BoreLedgePairSite(BrepEdgeRound Convex, BrepEdgeRound Concave, BrepVertexId Corner,
        BrepVertexId FarCorner, BrepFaceId Top, BrepFaceId Bore, BrepFaceId Front, BrepFaceId Cliff,
        BrepFaceId FarCap, BrepEdgeId Seam, BrepEdgeId FrontCliff, BrepEdgeId FarTop, BrepEdgeId FarFront);

    internal static bool TryRoundConvexBoreLedgePair(Brep stock, BrepEdgeRound a, BrepEdgeRound b, CancellationToken token,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId[] faces)
    {
        rounded = null;
        faces = [];
        token.ThrowIfCancellationRequested();
        var limit = Math.Min(5e-7, stock.Tolerance / 20);
        if (!(limit > 0 && a.Radius > 8 * limit && a.Radius == b.Radius) || a.Edge == b.Edge || stock.Shells.Length != 2)
            return false;
        try
        {
            if (!ReadBoreLedgePairSite(stock, a, b, limit, out var site) ||
                !TryRoundConvexBoreLedge(stock, site.Convex, token, out var first, out var pass) ||
                !MatchesBoreLedgeFirstPass(first, site, pass, limit) ||
                !TryBuildBoreLedgeSecondGeometry(first, site, pass, limit, token, out var prepared) ||
                !TryAssembleBoreLedgeSecond(first, site, pass, prepared, limit, token, out var candidate, out var added))
                return false;
            token.ThrowIfCancellationRequested();
            rounded = candidate;
            faces = [pass.Round, .. added];
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool ReadBoreLedgePairSite(Brep body, BrepEdgeRound one, BrepEdgeRound two, double limit,
        [NotNullWhen(true)] out BoreLedgePairSite? site)
    {
        site = null;
        var first = body.GetEdge(one.Edge);
        var second = body.GetEdge(two.Edge);
        if (first.StartVertex is not { } a || first.EndVertex is not { } b || a == b ||
            second.StartVertex is not { } c || second.EndVertex is not { } d || c == d ||
            new[] { a, b }.Intersect([c, d]).ToArray() is not [var w])
            return false;
        const double angle = 1e-5;
        var firstSign = body.GetEdgeConvexityAtVertex(one.Edge, w, angle);
        var secondSign = body.GetEdgeConvexityAtVertex(two.Edge, w, angle);
        if (!firstSign.HasValue || !secondSign.HasValue || firstSign == secondSign)
            return false;
        var (convex, concave) = firstSign.Value ? (one, two) : (two, one);
        var concaveEdge = body.GetEdge(concave.Edge);
        var other = concaveEdge.StartVertex == w ? concaveEdge.EndVertex!.Value : concaveEdge.StartVertex!.Value;
        var convexUses = body.GetRadialEdgeUses(convex.Edge).ToArray();
        var concaveUses = body.GetRadialEdgeUses(concave.Edge).ToArray();
        if (convexUses is not [var g0, var g1] || concaveUses is not [var r0, var r1] || g0.Face == g1.Face || r0.Face == r1.Face ||
            convexUses.Select(use => use.Face).Intersect(concaveUses.Select(use => use.Face)).ToArray() is not [var top] ||
            body.GetEdgeConvexityAtVertex(concave.Edge, other, angle) is not false || body.GetVertex(other).MassAttribute is not null)
            return false;
        var bore = g0.Face == top ? g1.Face : g0.Face;
        var front = r0.Face == top ? r1.Face : r0.Face;
        if (body.GetFace(top).Plane is not { } ledge || body.GetFace(front).Plane is not { } end ||
            body.GetFace(bore).SurfaceLabel is not CylinderFaceLabel cylinder ||
            !TryReadBoreLedgeEnd(body, convex.Edge, top, bore, w, out var lead) || lead.TopNeighbor != front ||
            lead.TopEdge != concave.Edge || lead.BoreNeighbor == front)
            return false;
        var cliff = lead.BoreNeighbor;
        var nearUses = EdgesAt(w);
        if (nearUses.Length != 4 || nearUses.Where(id => id != convex.Edge && id != concave.Edge && id != lead.BoreEdge).ToArray() is not [var rim] ||
            !HasBoreLedgePair(body, rim, front, cliff) || body.GetEdgeConvexityAtVertex(rim, w, angle) is not true ||
            !IsLine(lead.BoreEdge) ||
            body.GetFace(cliff).Plane is null)
            return false;

        var farUses = EdgesAt(other);
        if (farUses.Length != 3 || !TryReadBoreLedgeEnd(body, concave.Edge, top, front, other, out var distal) ||
            distal.TopNeighbor != distal.BoreNeighbor || distal.TopNeighbor == cliff || distal.TopNeighbor == bore ||
            !HasSimpleBoreLedgeLoop(body, distal.TopNeighbor) || body.GetFace(distal.TopNeighbor).Plane is not { } cap ||
            body.GetEdge(distal.TopEdge).MassAttribute is not null || body.GetEdge(distal.BoreEdge).MassAttribute is not null ||
            body.GetEdge(rim).MassAttribute is not null || !IsLine(concave.Edge) || !IsLine(distal.TopEdge) || !IsLine(distal.BoreEdge) || !IsLine(rim) ||
            !TryReadPlaneNormal(ledge, out var topNormal) || !TryReadPlaneNormal(end, out var endNormal) ||
            !TryReadPlaneNormal(cap, out var capNormal) ||
            !body.GetVertex(other).Point.OffsetFrom(body.GetVertex(w).Point).TryGetLengthAndDirection(out var length, out var direction) ||
            length <= 2 * one.Radius || Math.Abs(topNormal.Dot(endNormal)) > angle ||
            capNormal.Cross(direction).Length > angle || Math.Abs(cylinder.Frame.ZAxis.Dot(direction)) > angle)
            return false;
        var farLoop = body.GetLoop(body.GetFace(distal.TopNeighbor).Loops[0]);
        var firstPosition = FindRolloverTrim(farLoop, distal.TopEdge);
        var secondPosition = FindRolloverTrim(farLoop, distal.BoreEdge);
        if ((firstPosition + 1) % farLoop.TrimCount != secondPosition && (secondPosition + 1) % farLoop.TrimCount != firstPosition)
            return false;
        site = new(convex, concave, w, other, top, bore, front, cliff, distal.TopNeighbor, lead.BoreEdge, rim, distal.TopEdge, distal.BoreEdge);
        return true;

        BrepEdgeId[] EdgesAt(BrepVertexId vertex) => Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => TouchesBoreLedgeVertex(body.GetEdge(id), vertex)).ToArray();

        bool IsLine(BrepEdgeId id) => body.GetEdge(id) is { StartVertex: { } from, EndVertex: { } to } candidate && from != to &&
            FollowsBoxSegment(candidate, body.GetVertex(from).Point, body.GetVertex(to).Point, limit / 10);
    }

    private static bool MatchesBoreLedgeFirstPass(Brep body, BoreLedgePairSite site, ConvexBoreLedgeRound pass, double limit)
    {
        if ((pass.Top, pass.Bore, pass.Front, pass.Cliff, pass.HeldSeam, pass.Remainder) !=
            (site.Top, site.Bore, site.Front, site.Cliff, site.Seam, site.Concave.Edge) ||
            body.GetEdge(pass.TopRail).StartVertex is not { } p || body.GetEdge(pass.BoreRail).StartVertex is not { } q ||
            body.GetEdge(pass.EndRib) is not { StartVertex: { } rs, EndVertex: { } re } || rs != p || re != q ||
            body.GetEdge(pass.CliffArc) is not { StartVertex: { } ws, EndVertex: { } qe } || ws != site.Corner || qe != q ||
            !HasBoreLedgePair(body, pass.EndRib, pass.Round, pass.Front) ||
            !HasBoreLedgePair(body, pass.CliffArc, pass.Bore, pass.Front) ||
            !HasBoreLedgePair(body, pass.Remainder, pass.Top, pass.Front))
            return false;
        var remainder = body.GetEdge(pass.Remainder);
        if (!TouchesBoreLedgeVertex(remainder, p) || !TouchesBoreLedgeVertex(remainder, site.FarCorner) ||
            !HasOnly(p, [pass.TopRail, pass.EndRib, pass.Remainder]) || !HasOnly(q, [pass.BoreRail, pass.EndRib, pass.CliffArc]) ||
            body.GetEdgeConvexityAtVertex(pass.EndRib, p, 1e-5) is not false ||
            body.GetEdgeConvexityAtVertex(pass.Remainder, p, 1e-5) is not false ||
            !Leaving(remainder, p, out var line) || !Leaving(body.GetEdge(pass.EndRib), p, out var arc))
            return false;
        return line.Dot(arc) < 0 && line.Cross(arc).Length <= Math.Max(1e-10, limit);

        bool HasOnly(BrepVertexId vertex, BrepEdgeId[] expected)
        {
            var matches = 0;
            for (var i = 0; i < body.Edges.Length; i++)
            {
                if (!TouchesBoreLedgeVertex(body.Edges[i], vertex))
                    continue;
                if (!expected.Contains(new BrepEdgeId(i)))
                    return false;
                matches++;
            }
            return matches == expected.Length;
        }

        static bool Leaving(BrepEdge edge, BrepVertexId id, out Vector3d direction) => (edge.StartVertex == id
            ? edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right).FirstDerivative
            : edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left).FirstDerivative.Scale(-1)).TryNormalizeDirection(out direction);
    }

    private static bool HasBoreLedgePair(Brep body, BrepEdgeId edge, BrepFaceId a, BrepFaceId b) =>
        body.GetRadialEdgeUses(edge) is [var x, var y] && (x.Face == a && y.Face == b || x.Face == b && y.Face == a);

    private static int FindRolloverTrim(BrepLoop loop, BrepEdgeId id) =>
        Enumerable.Range(0, loop.TrimCount).Single(index => loop.GetTrim(index).Edge == id);
}
