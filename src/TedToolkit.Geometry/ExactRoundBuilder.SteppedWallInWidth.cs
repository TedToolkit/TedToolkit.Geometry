// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Preserves an in-width round on the stock's original back plane.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryRoundSteppedWallWithinWidth(Brep body, BrepEdgeRound round, SteppedWallStock stock,
        double reach, CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        var v = stock.Vertices;
        var near = body.GetVertex(v[0]).Point;
        var far = body.GetVertex(v[1]).Point;
        if (!TryCreateSteppedWallFullSection(stock.Wall, stock.Back, near, far, stock.Axis, round.Radius,
                reach, stock.Roundoff, out var surface, out var label))
            return false;

        var nearArc = surface.CreateIsoCurveAtU(0);
        var farArc = surface.CreateIsoCurveAtU(1);
        var backLower = new BrepVertexId(body.Vertices.Length);
        var outerLower = new BrepVertexId(backLower.Index + 1);
        var backUpper = new BrepVertexId(backLower.Index + 2);
        BrepVertex[] vertices = [.. body.Vertices, new(nearArc.ControlPoints[^1]), new(nearArc.ControlPoints[0]),
            new(farArc.ControlPoints[^1])];
        vertices[v[1].Index] = new(farArc.ControlPoints[0]);

        var backTop = FindSteppedWallEdge(body, v[5], v[1]);
        var wallTop = FindSteppedWallEdge(body, v[11], v[1]);
        var wallFoot = FindSteppedWallEdge(body, v[10], v[0]);
        var backFoot = new BrepEdgeId(body.Edges.Length);
        var upperArc = new BrepEdgeId(backFoot.Index + 1);
        var backRail = new BrepEdgeId(backFoot.Index + 2);
        var lowerArc = new BrepEdgeId(backFoot.Index + 3);
        var edges = new BrepEdge[body.Edges.Length + 4];
        body.Edges.CopyTo(edges);
        var clipped = new HashSet<BrepEdgeId>();
        if (!Clip(backTop, v[1], backUpper) || !Clip(wallTop, v[1], v[1]) || !Clip(wallFoot, v[0], outerLower))
            return false;
        edges[round.Edge.Index] = MakeEdge(surface.CreateIsoCurveAtV(0), outerLower, v[1]);
        edges[backFoot.Index] = MakeEdge(new LineSegment3d(vertices[backLower.Index].Point,
            vertices[v[0].Index].Point).ToBSplineCurve(), backLower, v[0]);
        edges[upperArc.Index] = MakeEdge(farArc, v[1], backUpper);
        edges[backRail.Index] = MakeEdge(surface.CreateIsoCurveAtV(1), backLower, backUpper);
        edges[lowerArc.Index] = MakeEdge(nearArc, outerLower, backLower);

        var roundId = new BrepFaceId(body.Faces.Length);
        var roundLoop = new BrepLoopId(body.Loops.Length);
        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        BrepFace[] faces = [.. body.Faces, new(surface, [roundLoop], surfaceLabel: label, firstSideIsReversed: false)];
        var originalStep = body.GetFace(stock.Step.Id);
        var plane = originalStep.Plane!;
        var domain = (originalStep.ModeledDomain ?? originalStep.Surface.ActiveSurfaceBounds)
            .Include(plane.GetParameters(vertices[backLower.Index].Point));
        faces[stock.Step.Id.Index] = new BrepFace(plane, domain, [stock.Step.Loop], originalStep.FirstSideIsReversed,
            originalStep.MassAttribute).WithTolerance(originalStep.Tolerance);
        if (!WriteCycle(stock.Back, [v[0], v[2], v[3], v[4], v[5], backUpper, backLower]) ||
            !WriteCycle(stock.Top, [backUpper, v[5], v[7], v[11], v[1]]) ||
            !WriteCycle(stock.Wall, [v[11], v[10], outerLower, v[1]]) ||
            !WriteCycle(stock.Step, [outerLower, v[10], v[9], v[2], v[0], backLower]))
            return false;
        loops[roundLoop.Index] = new(new BrepEdgeUse[]
        {
            RoundUse(round.Edge, false, new(0, 0), new(1, 0)), RoundUse(upperArc, false, new(1, 0), new(1, 1)),
            RoundUse(backRail, true, new(0, 1), new(1, 1)), RoundUse(lowerArc, true, new(0, 0), new(0, 1)),
        });

        var shells = body.Shells.ToArray();
        bool? materialReverse = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reverse = Opposite(shell, stock.Wall, round.Edge);
            if (reverse != Opposite(shell, stock.Top, upperArc) || reverse != Opposite(shell, stock.Back, backRail) ||
                reverse != Opposite(shell, stock.Step, lowerArc))
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                materialReverse = reverse;
            shells[i] = new(shell.Region, [.. shell.Faces, new(roundId, reverse)]);
        }
        if (materialReverse is not { } material)
            return false;
        faces[roundId.Index] = faces[roundId.Index].WithLoops([roundLoop], material);

        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            if (i == round.Edge.Index || body.GetAuthoredRadialUses(i) is not { } source)
                continue;
            var uses = new BrepEdgeUseReference[source.Length];
            for (var j = 0; j < source.Length; j++)
            {
                var use = source[j];
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var slots = Enumerable.Range(0, loop.TrimCount).Where(slot => loop.GetTrim(slot) is var trim &&
                    trim.Edge == new BrepEdgeId(i) && trim.IsReversed == use.IsUpper).ToArray();
                if (slots is not [var slot])
                    return false;
                uses[j] = use with { TrimIndex = slot };
            }
            radial[i] = uses;
        }

        var regions = body.Regions.ToArray();
        var staged = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(staged, [backLower, outerLower, backUpper, v[1]], stock.Roundoff, out var covered))
            return false;
        var candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var edge in clipped.Concat([round.Edge, backFoot, upperArc, backRail, lowerArc]))
            if (candidate.GetRadialEdgeUses(edge).Length != 2 ||
                !(clipped.Contains(edge) ? TryCertifySteppedWallAffineTrim(candidate, edge, reach, stock.Roundoff, token) :
                    candidate.TryBoundEdgeTrimGap(edge, reach, out _, token)))
                return false;
        rounded = candidate;
        roundFace = roundId;
        return true;

        bool Clip(BrepEdgeId id, BrepVertexId corner, BrepVertexId replacement)
        {
            var source = body.GetEdge(id);
            if (!TryCertifySteppedWallAffineTrim(body, id, reach, stock.Roundoff, token) ||
                !TryClipSteppedWallLine(source, corner, vertices[replacement.Index].Point, out var kept) ||
                kept.Curve is not BSplineCurve curve ||
                !ReadInnerLPrismAffineForm(source.Curve, source.Interval).TryBoundCorrespondenceGap(kept.Interval,
                    curve, kept.Interval, out var gap, cancellationToken: token) || gap > reach)
                return false;
            edges[id.Index] = source.StartVertex == corner ? kept with { StartVertex = replacement } :
                kept with { EndVertex = replacement };
            clipped.Add(id);
            return true;
        }

        bool WriteCycle(PlanarTaperFace owner, BrepVertexId[] outline)
        {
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
                var oldUse = owner.Uses.SingleOrDefault(use => use.Edge == id);
                ICurve3d uv;
                if (id != round.Edge && oldUse.ParameterCurve is { } carrier)
                {
                    var opposite = oldUse.IsReversed != reversed;
                    if (reverse.HasValue && reverse.Value != opposite)
                        return false;
                    reverse = opposite;
                    uv = clipped.Contains(id) ? new BoundedUvCurve(carrier, edge.Interval) : carrier;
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

    private static bool TryCreateSteppedWallFullSection(PlanarTaperFace side, PlanarTaperFace back, Point3d start,
        Point3d end, Vector3d axis, double radius, double reach, double roundoff,
        [NotNullWhen(true)] out BSplineSurface? surface, [NotNullWhen(true)] out CylinderFaceLabel? label)
    {
        surface = null;
        if (!TryBuildStraightBlendSection(side, back, start, end, axis, 1, radius, false, reach,
                out var section, out label) || label is null)
            return false;
        var outer = start.Along(back.Inward, radius);
        if (!Near(section.ControlPoints[0], outer, roundoff))
            section = section.Reverse();
        if (!Near(section.ControlPoints[0], outer, roundoff) ||
            !Near(section.ControlPoints[^1], start.Along(side.Inward, radius), roundoff) ||
            section.Degree != 2 || section.ControlPoints.Length != 3 || !Near(section.ControlPoints[1], start, roundoff) ||
            section.Weights.Length != 3 || section.Weights.ToArray().Any(weight => !(weight > 0 && double.IsFinite(weight))))
            return false;
        var result = BSplineSurface.CreateExtrusion(section.Reparameterize(new(0, 1)), axis.Scale(end.OffsetFrom(start).Dot(axis)));
        if (!result.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
            return false;
        surface = result;
        return true;
    }
}
