// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the wide wall and ledge cuts in solidcore-ops/tests/issue_2845_stepped_wall.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private enum SteppedLedgeContact { BeforeWallTip, AtWallTip, PastWallTip }

    internal static bool TryRoundSteppedWallPairedOverflow(Brep body, BrepEdgeRound first, BrepEdgeRound second,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? rounded,
        out BrepFaceId firstRound, out BrepFaceId secondRound)
    {
        rounded = null;
        firstRound = secondRound = default;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (8, 18, 12, 8) ||
            first.Edge == second.Edge || (uint)first.Edge.Index >= (uint)body.Edges.Length ||
            (uint)second.Edge.Index >= (uint)body.Edges.Length || !double.IsFinite(first.Radius) ||
            first.Radius != second.Radius || !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;

        try
        {
            var reach = Math.Min(body.Tolerance, tolerance);
            if (!(reach > 0 && double.IsFinite(reach)))
                return false;
            var firstIsWall = TryReadSteppedWall(body, first.Edge, reach, token, out var stock);
            if (!firstIsWall && !TryReadSteppedWall(body, second.Edge, reach, token, out stock))
                return false;
            if (stock is null)
                return false;

            var wall = firstIsWall ? first : second;
            var ledge = firstIsWall ? second : first;
            var v = stock.Vertices;
            if (FindSteppedWallEdge(body, v[3], v[2]) != ledge.Edge ||
                !HasSteppedWallOwners(body, ledge.Edge, stock.LedgeSide.Id, stock.Back.Id))
                return false;

            var wallCorner = body.GetVertex(v[0]).Point;
            var bottom = body.GetVertex(v[3]).Point;
            var top = body.GetVertex(v[2]).Point;
            var ledgeWidth = wallCorner.OffsetFrom(top).Dot(stock.Wall.Inward);
            var radius = ledge.Radius;
            var allowance = 8 * stock.Roundoff;
            if (!(radius > allowance && Math.Abs(radius - stock.Width) > allowance &&
                  stock.Width + ledgeWidth - radius > allowance && stock.Depth - radius > allowance) ||
                !TryCreateSteppedWallFullSection(stock.LedgeSide, stock.Back, bottom, top, stock.Axis,
                    radius, reach, stock.Roundoff, out var surface, out var label))
                return false;
            if (!TryReadLedgeContact(surface.CreateIsoCurveAtU(1), wallCorner, stock, radius, ledgeWidth,
                    out var contact, out var crossing))
                return false;

            var reachesInnerCrease = radius > stock.Width;
            Brep? upper;
            BrepFaceId wallRound;
            if (reachesInnerCrease
                ? !TryRoundSteppedWallOverflow(body, wall, tolerance, token, out upper, out wallRound)
                : !TryRoundSteppedWallWithinWidth(body, wall, stock, reach, token, out upper, out wallRound))
                return false;

            if (upper is null || !TryAssembleSteppedWallPair(body, upper, stock, wall, ledge, wallRound, surface, label,
                    reachesInnerCrease, contact, crossing, reach, token, out rounded))
                return false;
            var ledgeRound = new BrepFaceId(upper.Faces.Length);
            (firstRound, secondRound) = firstIsWall ? (wallRound, ledgeRound) : (ledgeRound, wallRound);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadLedgeContact(BSplineCurve cap, Point3d wallCorner, SteppedWallStock stock,
        double radius, double width, out SteppedLedgeContact contact, out Point3d? crossing)
    {
        contact = default;
        crossing = null;
        var allowance = 8 * stock.Roundoff;
        if (radius < width - allowance)
        {
            // Positive Bernstein weights keep the entire lower arc on the ledge side of the wall tip.
            return cap.ControlPoints.ToArray().All(point => point.OffsetFrom(wallCorner).Dot(stock.Wall.Inward) < -allowance);
        }
        if (radius == width)
        {
            contact = SteppedLedgeContact.AtWallTip;
            return Near(cap.ControlPoints[^1], wallCorner, stock.Roundoff) &&
                cap.ControlPoints[..^1].ToArray().All(point => point.OffsetFrom(wallCorner).Dot(stock.Wall.Inward) < -allowance);
        }

        contact = SteppedLedgeContact.PastWallTip;
        // Over the common x interval the difference of the squared distances to the two
        // centers is at least width². The lower retained silhouette contains the upper one.
        if (!(radius > width + allowance && width * width > allowance * (2 * radius + allowance)) ||
            cap.IntersectPlane(new Plane3d(wallCorner, stock.Wall.Inward)) is not
                [{ IsRange: false, Parameters.Min: var cut }] || !(cap.DomainStart < cut && cut < cap.DomainEnd))
            return false;
        var point = cap.Evaluate(cut);
        if (!Near(point, wallCorner.Along(stock.Back.Inward, radius - Math.Sqrt(width * (2 * radius - width))), stock.Roundoff))
            return false;
        crossing = point;
        return true;
    }

    private static bool TryAssembleSteppedWallPair(Brep original, Brep upper, SteppedWallStock stock,
        BrepEdgeRound wall, BrepEdgeRound ledge, BrepFaceId wallRound, BSplineSurface surface, CylinderFaceLabel label,
        bool reachesInnerCrease, SteppedLedgeContact contact, Point3d? crossing, double reach, CancellationToken token,
        [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var v = stock.Vertices;
        var foot = FindSteppedWallEdge(original, v[0], v[10]);
        var authoredStep = FindSteppedWallEdge(original, v[0], v[2]);
        var backFloor = FindSteppedWallEdge(original, v[3], v[4]);
        var sideFloor = FindSteppedWallEdge(original, v[3], v[8]);
        var sideStep = FindSteppedWallEdge(original, v[2], v[9]);
        var wallLower = OppositeVertex(upper.GetEdge(wall.Edge), v[1]);
        var sharedLoop = upper.GetLoop(stock.Step.Loop).Edges.ToArray();
        var backStep = sharedLoop.Single(use => use.Edge != authoredStep &&
            HasSteppedWallOwners(upper, use.Edge, stock.Step.Id, stock.Back.Id)).Edge;
        var backTrack = OppositeVertex(upper.GetEdge(backStep), v[0]);
        var wallArc = sharedLoop.Single(use => HasSteppedWallOwners(upper, use.Edge, stock.Step.Id, wallRound)).Edge;
        var arcEnd = OppositeVertex(upper.GetEdge(wallArc), wallLower);
        if (!HasSteppedWallOwners(original, foot, stock.Step.Id, stock.Wall.Id) ||
            !CertifySteppedWallFootImprint(original, upper, foot, v[0], v[10], wallLower, stock.Back.Inward, crossing,
                reach, stock.Roundoff, token))
            return false;

        var bottomSection = surface.CreateIsoCurveAtU(0);
        var topSection = surface.CreateIsoCurveAtU(1);
        var atTip = contact == SteppedLedgeContact.AtWallTip;
        var beforeTip = contact == SteppedLedgeContact.BeforeWallTip;
        var pastTip = contact == SteppedLedgeContact.PastWallTip;
        var backBottom = new BrepVertexId(upper.Vertices.Length);
        var backTop = atTip ? v[0] : new BrepVertexId(backBottom.Index + 1);
        BrepVertex[] vertices = atTip ? [.. upper.Vertices, new(bottomSection.ControlPoints[^1])] :
            [.. upper.Vertices, new(bottomSection.ControlPoints[^1]), new(topSection.ControlPoints[^1])];
        vertices[v[2].Index] = new(topSection.ControlPoints[0]);
        vertices[v[3].Index] = new(bottomSection.ControlPoints[0]);

        var backRail = new BrepEdgeId(upper.Edges.Length);
        var bottomArc = new BrepEdgeId(backRail.Index + 1);
        var topArc = beforeTip ? new BrepEdgeId(bottomArc.Index + 1) : authoredStep;
        var edges = new BrepEdge[upper.Edges.Length + (beforeTip ? 3 : 2)];
        upper.Edges.CopyTo(edges);
        var restricted = new HashSet<BrepEdgeId>();
        if (!Clip(backFloor, v[3], backBottom) || !Clip(sideFloor, v[3], v[3]) || !Clip(sideStep, v[2], v[2]) ||
            pastTip && !Clip(backStep, v[0], backTop) || beforeTip && !Clip(authoredStep, v[2], backTop))
            return false;
        edges[ledge.Edge.Index] = MakeEdge(surface.CreateIsoCurveAtV(0), v[3], v[2]);
        edges[topArc.Index] = MakeEdge(topSection, v[2], backTop);
        edges[backRail.Index] = MakeEdge(surface.CreateIsoCurveAtV(1), backBottom, backTop);
        edges[bottomArc.Index] = MakeEdge(bottomSection, v[3], backBottom);

        var loops = new BrepLoop[upper.Loops.Length + 1];
        upper.Loops.CopyTo(loops);
        var round = new BrepFaceId(upper.Faces.Length);
        var roundLoop = new BrepLoopId(upper.Loops.Length);
        BrepFace[] faces = [.. upper.Faces, new(surface, [roundLoop], surfaceLabel: label, firstSideIsReversed: false)];
        BrepVertexId[] before = beforeTip ? [v[0]] : [];
        BrepVertexId[] backWallTail;
        if (reachesInnerCrease)
            backWallTail = [];
        else
        {
            var wallLoop = upper.GetLoop(upper.GetFace(wallRound).Loops[0]);
            var wallBackRail = wallLoop.Edges.ToArray().Single(use =>
                HasSteppedWallOwners(upper, use.Edge, stock.Back.Id, wallRound)).Edge;
            backWallTail = [v[5], OppositeVertex(upper.GetEdge(wallBackRail), backTrack)];
        }
        BrepVertexId[] stepWallTail = reachesInnerCrease ? [arcEnd] : [];
        if (!WriteCycle(stock.Back, [backTrack, .. before, backTop, backBottom, v[4], .. backWallTail]) ||
            !WriteCycle(stock.Floor, [v[6], v[4], backBottom, v[3], v[8]]) ||
            !WriteCycle(stock.LedgeSide, [v[9], v[8], v[3], v[2]]) ||
            !WriteCycle(stock.Step, [wallLower, v[10], v[9], v[2], backTop, .. before, backTrack, .. stepWallTail]))
            return false;
        loops[roundLoop.Index] = new(new BrepEdgeUse[]
        {
            RoundUse(ledge.Edge, false, new(0, 0), new(1, 0)), RoundUse(topArc, false, new(1, 0), new(1, 1)),
            RoundUse(backRail, true, new(0, 1), new(1, 1)), RoundUse(bottomArc, true, new(0, 0), new(0, 1)),
        });

        var shells = upper.Shells.ToArray();
        bool? materialReverse = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reverse = Opposite(shell, stock.LedgeSide, ledge.Edge);
            if (reverse != Opposite(shell, stock.Step, topArc) || reverse != Opposite(shell, stock.Back, backRail) ||
                reverse != Opposite(shell, stock.Floor, bottomArc))
                return false;
            if (!upper.GetRegion(shell.Region).IsVoid)
                materialReverse = reverse;
            shells[i] = new(shell.Region, [.. shell.Faces, new(round, reverse)]);
        }
        if (materialReverse is not { } material)
            return false;
        faces[round.Index] = faces[round.Index].WithLoops([roundLoop], material);

        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < upper.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == ledge.Edge || id == topArc || upper.GetAuthoredRadialUses(i) is not { } source)
                continue;
            var relocated = new BrepEdgeUseReference[source.Length];
            for (var j = 0; j < source.Length; j++)
            {
                var use = source[j];
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var slots = Enumerable.Range(0, loop.TrimCount).Where(slot =>
                    loop.GetTrim(slot) is var trim && trim.Edge == id && trim.IsReversed == use.IsUpper).ToArray();
                if (slots is not [var slot])
                    return false;
                relocated[j] = use with { TrimIndex = slot };
            }
            radial[i] = relocated;
        }

        var regions = upper.Regions.ToArray();
        var staged = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: upper.Tolerance);
        BrepVertexId[] generated = atTip ? [v[2], v[3], backBottom] : [v[2], v[3], backTop, backBottom];
        if (!TryCoverTaperedWedgeRoundoff(staged, generated, stock.Roundoff, out var covered))
            return false;
        staged = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: upper.Tolerance);
        var candidate = BrepStitcher.KeepFaces(staged, Enumerable.Repeat(true, faces.Length).ToArray(),
                out var mapped, out var mappedVertices, keepRadialOrder: true).ReanchorAuthoredRadialUses(token);
        if (mappedVertices.ContainsKey(v[0]) == pastTip ||
            !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in restricted.Concat([wall.Edge, ledge.Edge, foot, topArc, backRail, bottomArc, wallArc]))
        {
            if (!mapped.TryGetValue(id, out var current) || candidate.GetRadialEdgeUses(current).Length != 2 ||
                !(restricted.Contains(id) ? TryCertifySteppedWallAffineTrim(candidate, current, reach, stock.Roundoff, token) :
                    candidate.TryBoundEdgeTrimGap(current, reach, out _, token)))
                return false;
        }
        token.ThrowIfCancellationRequested();
        rounded = candidate;
        return true;

        bool Clip(BrepEdgeId id, BrepVertexId corner, BrepVertexId replacement)
        {
            var source = upper.GetEdge(id);
            if (!TryCertifySteppedWallAffineTrim(upper, id, reach, stock.Roundoff, token) ||
                !TryClipSteppedWallLine(source, corner, vertices[replacement.Index].Point, out var clipped) ||
                clipped.Curve is not BSplineCurve curve ||
                !ReadInnerLPrismAffineForm(source.Curve, source.Interval).TryBoundCorrespondenceGap(clipped.Interval,
                    curve, clipped.Interval, out var gap, cancellationToken: token) || gap > reach)
                return false;
            edges[id.Index] = source.StartVertex == corner ? clipped with { StartVertex = replacement } :
                clipped with { EndVertex = replacement };
            restricted.Add(id);
            return true;
        }

        bool WriteCycle(PlanarTaperFace owner, BrepVertexId[] outline)
        {
            var held = upper.GetLoop(owner.Loop).Edges.ToArray();
            var uses = new BrepEdgeUse[outline.Length];
            bool? reverse = null;
            for (var i = 0; i < outline.Length; i++)
            {
                var from = outline[i];
                var to = outline[(i + 1) % outline.Length];
                var index = Array.FindIndex(edges, edge => HasEnds(edge, from, to));
                if (index < 0)
                    return false;
                var id = new BrepEdgeId(index);
                var edge = edges[index];
                var reversed = edge.EndVertex == from;
                var previous = held.SingleOrDefault(use => use.Edge == id);
                ICurve3d uv;
                if (id != ledge.Edge && id != topArc && previous.ParameterCurve is { } previousCurve)
                {
                    var opposite = previous.IsReversed != reversed;
                    if (reverse.HasValue && reverse.Value != opposite)
                        return false;
                    reverse = opposite;
                    uv = restricted.Contains(id) ? new BoundedUvCurve(previousCurve, edge.Interval) : previousCurve;
                }
                else
                    uv = ProjectPlane(faces[owner.Id.Index], edge);
                uses[i] = new(id, reversed, uv);
            }
            if (reverse is null)
                return false;
            if (reverse.Value)
            {
                Array.Reverse(uses);
                for (var i = 0; i < uses.Length; i++)
                    uses[i] = uses[i] with { IsReversed = !uses[i].IsReversed };
            }
            loops[owner.Loop.Index] = new(uses);
            return true;
        }

        bool Opposite(BrepShell shell, PlanarTaperFace owner, BrepEdgeId id) =>
            shell.Faces.ToArray().Single(use => use.Face == owner.Id).IsReversed ^
            (loops[owner.Loop.Index].Edges.ToArray().Single(use => use.Edge == id).IsReversed ==
             loops[roundLoop.Index].Edges.ToArray().Single(use => use.Edge == id).IsReversed);

        BrepEdgeUse RoundUse(BrepEdgeId id, bool reversed, Point2d first, Point2d last)
        {
            var range = edges[id.Index].Interval;
            return new(id, reversed, new BSplineCurve2d(1, [first, last], [range.Min, range.Min, range.Max, range.Max]));
        }

        static BrepEdge MakeEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);
    }

    private static bool CertifySteppedWallFootImprint(Brep original, Brep upper, BrepEdgeId id, BrepVertexId tip,
        BrepVertexId front, BrepVertexId rail, Vector3d inward, Point3d? crossing, double reach, double roundoff,
        CancellationToken token)
    {
        var source = original.GetEdge(id);
        var kept = upper.GetEdge(id);
        if (!HasEnds(kept, front, rail) || !original.TryBoundEdgeTrimGap(id, reach, out _, token))
            return false;
        var interval = source.Interval;
        var tipAtStart = source.StartVertex == tip;
        var tipClock = tipAtStart ? interval.Min : interval.Max;
        var railClock = tipAtStart ? kept.Interval.Min : kept.Interval.Max;
        if (!(tipAtStart ? tipClock < railClock && kept.Interval.Max == interval.Max :
                railClock < tipClock && kept.Interval.Min == interval.Min))
            return false;

        // A crossing in the open edge makes two imprinted spans. Before or at the tip the
        // removed foot has one nonempty span. The whole-edge certificate restricts to either.
        var split = tipClock;
        if (crossing is { } point)
        {
            if (original.ClosestPointOnEdge(id, point, 0) is not { EdgeParameter: { } parameter } hit || hit.Distance > roundoff ||
                !(tipAtStart ? tipClock < parameter && parameter < railClock : railClock < parameter && parameter < tipClock) ||
                !(upper.GetVertex(rail).Point.OffsetFrom(point).Dot(inward) > 8 * roundoff &&
                    point.OffsetFrom(original.GetVertex(tip).Point).Dot(inward) > 8 * roundoff))
                return false;
            split = parameter;
        }

        var nearRail = new ParameterInterval(Math.Min(railClock, split), Math.Max(railClock, split));
        foreach (var use in original.GetRadialEdgeUses(id))
        {
            token.ThrowIfCancellationRequested();
            var face = original.GetFace(use.Face);
            var trim = original.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.ParameterCurve is not { } pcurve || trim.Edge != id)
                return false;
            var acrossWallBand = new BoundedUvCurve(pcurve, nearRail);
            if (split != tipClock)
            {
                var nearTip = new ParameterInterval(Math.Min(tipClock, split), Math.Max(tipClock, split));
                var acrossLedgeBand = new BoundedUvCurve(pcurve, nearTip);
                var first = acrossWallBand.Evaluate(split);
                var second = acrossLedgeBand.Evaluate(split);
                if (Math.Abs(first.X - second.X) > roundoff || Math.Abs(first.Y - second.Y) > roundoff)
                    return false;
            }
        }
        return true;
    }

    private static BrepEdgeId FindSteppedWallEdge(Brep body, BrepVertexId a, BrepVertexId b) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
            .Single(id => HasEnds(body.GetEdge(id), a, b));

    private static BrepVertexId OppositeVertex(BrepEdge edge, BrepVertexId at) =>
        edge.StartVertex == at && edge.EndVertex is { } end ? end :
        edge.EndVertex == at && edge.StartVertex is { } start ? start :
        throw new InvalidOperationException("A stepped wall boundary has no opposite endpoint.");

    private static bool HasEnds(BrepEdge edge, BrepVertexId a, BrepVertexId b) =>
        edge.StartVertex == a && edge.EndVertex == b || edge.StartVertex == b && edge.EndVertex == a;

    private static bool HasSteppedWallOwners(Brep body, BrepEdgeId id, BrepFaceId a, BrepFaceId b) =>
        body.GetRadialEdgeUses(id) is [var first, var last] &&
        (first.Face == a && last.Face == b || first.Face == b && last.Face == a);
}
