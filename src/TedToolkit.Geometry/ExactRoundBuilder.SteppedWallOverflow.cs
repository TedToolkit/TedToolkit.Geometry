// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Continues a wall round to its inner crease in solidcore-ops/tests/issue_2845_stepped_wall.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // Vertex and face roles come from the reconstructed local profile, independent of record ordering.
    private sealed record SteppedWallStock(BrepVertexId[] Vertices, PlanarTaperFace Back, PlanarTaperFace Front,
        PlanarTaperFace Inner, PlanarTaperFace Wall, PlanarTaperFace Top, PlanarTaperFace Floor,
        PlanarTaperFace LedgeSide, PlanarTaperFace Step, Vector3d Axis, double Width, double Depth,
        double Height, double Roundoff);

    internal static bool TryRoundSteppedWallOverflow(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (8, 18, 12, 8) ||
            !(tolerance > 0 && double.IsFinite(tolerance) && double.IsFinite(selection.Radius)) ||
            (uint)selection.Edge.Index >= (uint)body.Edges.Length)
            return false;

        try
        {
            var reach = Math.Min(body.Tolerance, tolerance);
            if (!(reach > 0 && double.IsFinite(reach)) ||
                !TryReadSteppedWall(body, selection.Edge, reach, token, out var stock))
                return false;
            var radius = selection.Radius;
            if (!(radius - stock.Width > 8 * stock.Roundoff && stock.Depth - radius > 8 * stock.Roundoff))
                return false;

            var sourceStart = body.GetVertex(stock.Vertices[0]).Point;
            var sourceEnd = body.GetVertex(stock.Vertices[1]).Point;
            if (!TryBuildStraightBlendSection(stock.Wall, stock.Back, sourceStart, sourceEnd, stock.Axis, 1,
                    radius, false, reach, out var quarter, out var label) || label is null)
                return false;
            var outer = sourceStart.Along(stock.Back.Inward, radius);
            if (!Near(quarter.ControlPoints[0], outer, stock.Roundoff))
                quarter = quarter.Reverse();
            if (!Near(quarter.ControlPoints[0], outer, stock.Roundoff) ||
                quarter.IntersectPlane(new Plane3d(stock.Inner.Corners[0], stock.Inner.Inward)) is not
                    [{ IsRange: false, Parameters.Min: var cut }] ||
                !(quarter.DomainStart < cut && cut < quarter.DomainEnd))
                return false;

            // Restrict the original rational meridian at its unique inner-wall crossing.
            // The axial copy shares its complete clock and weights.
            var meridian = quarter.Extract(new(quarter.DomainStart, cut)).Reparameterize(new(0, 1));
            var controls = meridian.ControlPoints.ToArray();
            if (meridian.Weights.IsEmpty || meridian.Weights.ToArray().Any(w => !(w > 0 && double.IsFinite(w))))
                return false;
            var inner = sourceStart.Along(stock.Wall.Inward, stock.Width).Along(stock.Back.Inward,
                radius - Math.Sqrt(stock.Width * (2 * radius - stock.Width)));
            if (!Near(controls[^1], inner, stock.Roundoff))
                return false;
            foreach (var control in controls)
            {
                var d = control.OffsetFrom(sourceStart);
                var u = d.Dot(stock.Wall.Inward);
                var v = d.Dot(stock.Back.Inward);
                if (!(u >= -stock.Roundoff && u <= stock.Width + stock.Roundoff &&
                    v > stock.Roundoff && v < stock.Depth - stock.Roundoff &&
                    Math.Abs(d.Dot(stock.Axis)) <= stock.Roundoff))
                    return false;
            }
            var surface = new BSplineSurface(1, meridian.Degree,
                [.. controls, .. controls.Select(point => point.Along(stock.Axis, stock.Height))],
                [0, 0, 1, 1], meridian.Knots, [.. meridian.Weights, .. meridian.Weights]);
            if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
                !TryAssembleSteppedWallOverflow(body, selection.Edge, stock, surface, label, reach, token, out rounded))
                return false;
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadSteppedWall(Brep body, BrepEdgeId selected, double reach, CancellationToken token,
        [NotNullWhen(true)] out SteppedWallStock? stock)
    {
        stock = null;
        if (!TryReadTaperFaces(body, reach, out var faces) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward ||
            body.GetEdge(selected) is not { StartVertex: { } start, EndVertex: { } end } ||
            body.GetRadialEdgeUses(selected) is not [var a, var b] || a.Face == b.Face)
            return false;

        var back = faces[a.Face.Index];
        var wall = faces[b.Face.Index];
        if (back.Uses.Length != 6)
            (back, wall) = (wall, back);
        if (back.Uses.Length != 6 || wall.Uses.Length != 4 ||
            Math.Abs(back.Inward.Dot(wall.Inward)) > AngularRoundoff ||
            !TryReadPlanarRoundCap(body, faces, back, wall, selected, start, out var step) ||
            !TryReadPlanarRoundCap(body, faces, back, wall, selected, end, out var top))
            return false;

        var origin = body.GetVertex(start).Point;
        if (step.FirstEnd.OffsetFrom(origin).Dot(wall.Inward) > 0)
        {
            (start, end) = (end, start);
            (step, top) = (top, step);
            origin = body.GetVertex(start).Point;
        }

        var rise = body.GetVertex(end).Point.OffsetFrom(origin);
        if (!rise.TryGetLengthAndDirection(out var height, out var axis) ||
            Math.Abs(axis.Dot(back.Inward)) > AngularRoundoff || Math.Abs(axis.Dot(wall.Inward)) > AngularRoundoff ||
            step.Face.Uses.Length != 4 || top.Face.Uses.Length != 4 ||
            step.Face.Inward.Dot(axis) > -1 + AngularRoundoff || top.Face.Inward.Dot(axis) > -1 + AngularRoundoff)
            return false;

        var width = top.FirstEnd.OffsetFrom(origin).Dot(wall.Inward);
        var ledge = -step.FirstEnd.OffsetFrom(origin).Dot(wall.Inward);
        var depth = step.SecondEnd.OffsetFrom(origin).Dot(back.Inward);
        var baseHeight = body.Vertices.ToArray().Max(vertex => -vertex.Point.OffsetFrom(origin).Dot(axis));
        var span = Math.Max(Math.Max(width + ledge, depth), height + baseHeight);
        var roundoff = Math.Min(reach / 16, Math.Max(1, span) * CertifiedGeometry.Gamma(256));
        if (!(roundoff > 0 && Math.Min(Math.Min(width, ledge), Math.Min(depth, Math.Min(height, baseHeight))) > 8 * roundoff))
            return false;

        Point3d At(double u, double v, double h) =>
            origin.Along(wall.Inward, u).Along(back.Inward, v).Along(axis, h);

        Point3d[] corners =
        [
            At(0, 0, 0), At(0, 0, height), At(-ledge, 0, 0), At(-ledge, 0, -baseHeight),
            At(width, 0, -baseHeight), At(width, 0, height), At(width, depth, -baseHeight), At(width, depth, height),
            At(-ledge, depth, -baseHeight), At(-ledge, depth, 0), At(0, depth, 0), At(0, depth, height),
        ];
        var vertices = new BrepVertexId[corners.Length];
        var seen = new HashSet<BrepVertexId>();
        for (var i = 0; i < corners.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var matches = Enumerable.Range(0, body.Vertices.Length).Select(index => new BrepVertexId(index))
                .Where(id => Near(body.GetVertex(id).Point, corners[i], roundoff)).ToArray();
            if (matches is not [var matched] || !seen.Add(matched) || body.GetVertex(matched).MassAttribute is not null)
                return false;
            vertices[i] = matched;
        }
        if (vertices[0] != start || vertices[1] != end)
            return false;

        var bounds = new HashSet<BrepFaceId>();
        if (!Match(back, [0, 1, 2, 3, 4, 5], back.Inward) ||
            !Match(wall, [0, 1, 10, 11], wall.Inward) ||
            !Match(step.Face, [0, 2, 9, 10], axis.Scale(-1)) ||
            !Match(top.Face, [1, 5, 7, 11], axis.Scale(-1)) ||
            !Find([6, 7, 8, 9, 10, 11], back.Inward.Scale(-1), out var front) ||
            !Find([4, 5, 6, 7], wall.Inward.Scale(-1), out var inner) ||
            !Find([3, 4, 6, 8], axis, out var floor) ||
            !Find([2, 3, 8, 9], wall.Inward, out var ledgeSide))
            return false;
        stock = new(vertices, back, front, inner, wall, top.Face, floor, ledgeSide, step.Face,
            axis, width, depth, height, roundoff);
        return true;

        bool Find(int[] indices, Vector3d inward, [NotNullWhen(true)] out PlanarTaperFace? face)
        {
            face = faces.SingleOrDefault(candidate => SameCorners(candidate, indices));
            return face is not null && Match(face, indices, inward);
        }

        bool SameCorners(PlanarTaperFace face, int[] indices) => face.Corners.Length == indices.Length &&
            face.Corners.ToHashSet().SetEquals(indices.Select(index => body.GetVertex(vertices[index]).Point));

        bool Match(PlanarTaperFace face, int[] indices, Vector3d inward) =>
            SameCorners(face, indices) && bounds.Add(face.Id) && face.Inward.Dot(inward) >= 1 - AngularRoundoff &&
            body.GetFace(face.Id) is { Plane: not null, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, ScrewSweepDefinition: null, SurfaceLabel: null } actual &&
            face.Uses.All(use => body.GetEdge(use.Edge) is { CurveLabel: null, MassAttribute: null });
    }

    private static bool TryAssembleSteppedWallOverflow(Brep body, BrepEdgeId selected, SteppedWallStock stock,
        BSplineSurface surface, CylinderFaceLabel label, double reach, CancellationToken token,
        [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var v = stock.Vertices;
        var innerFoot = new BrepVertexId(body.Vertices.Length);
        var innerLower = new BrepVertexId(innerFoot.Index + 1);
        var outerLower = new BrepVertexId(innerFoot.Index + 2);
        var innerUpper = v[5];
        var outerUpper = v[1];
        var ledgePoint = body.GetVertex(v[0]).Point.Along(stock.Wall.Inward, stock.Width);
        var nearArc = surface.CreateIsoCurveAtU(0);
        var farArc = surface.CreateIsoCurveAtU(1);
        BrepVertex[] vertices = [.. body.Vertices, new(ledgePoint), new(nearArc.ControlPoints[^1]), new(nearArc.ControlPoints[0])];
        vertices[innerUpper.Index] = new(farArc.ControlPoints[^1]);
        vertices[outerUpper.Index] = new(farArc.ControlPoints[0]);

        var upperArc = Original(v[5], v[1]);
        var innerEdge = Original(v[4], v[5]);
        var innerTop = Original(v[7], v[5]);
        var outerTop = Original(v[11], v[1]);
        var outerFoot = Original(v[10], v[0]);
        var backFoot = new BrepEdgeId(body.Edges.Length);
        var innerStep = new BrepEdgeId(backFoot.Index + 1);
        var innerRail = new BrepEdgeId(backFoot.Index + 2);
        var lowerArc = new BrepEdgeId(backFoot.Index + 3);
        var edges = new BrepEdge[body.Edges.Length + 4];
        body.Edges.CopyTo(edges);
        var restricted = new HashSet<BrepEdgeId>();
        if (!Clip(innerEdge, v[5], innerFoot) || !Clip(innerTop, v[5], innerUpper) ||
            !Clip(outerTop, v[1], outerUpper) || !Clip(outerFoot, v[0], outerLower))
            return false;
        edges[selected.Index] = MakeEdge(surface.CreateIsoCurveAtV(0), outerLower, outerUpper);
        edges[upperArc.Index] = MakeEdge(farArc, outerUpper, innerUpper);
        edges[backFoot.Index] = Segment(innerFoot, v[0]);
        edges[innerStep.Index] = Segment(innerFoot, innerLower);
        edges[innerRail.Index] = MakeEdge(surface.CreateIsoCurveAtV(1), innerLower, innerUpper);
        edges[lowerArc.Index] = MakeEdge(nearArc, outerLower, innerLower);

        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        BrepFace[] faces = [.. body.Faces, new(surface, [new(body.Loops.Length)], surfaceLabel: label, firstSideIsReversed: false)];
        var originalStep = body.GetFace(stock.Step.Id);
        var plane = originalStep.Plane!;
        var modeled = originalStep.ModeledDomain ?? originalStep.Surface.ActiveSurfaceBounds;
        var chart = modeled.Include(plane.GetParameters(vertices[innerFoot.Index].Point))
            .Include(plane.GetParameters(vertices[innerLower.Index].Point));
        faces[stock.Step.Id.Index] = new BrepFace(plane, chart, [stock.Step.Loop], originalStep.FirstSideIsReversed,
            originalStep.MassAttribute).WithTolerance(originalStep.Tolerance);
        if (!WriteCycle(stock.Back, [v[0], v[2], v[3], v[4], innerFoot]) ||
            !WriteCycle(stock.Inner, [innerFoot, v[4], v[6], v[7], innerUpper, innerLower]) ||
            !WriteCycle(stock.Wall, [v[11], v[10], outerLower, outerUpper]) ||
            !WriteCycle(stock.Top, [innerUpper, v[7], v[11], outerUpper]) ||
            !WriteCycle(stock.Step, [outerLower, v[10], v[9], v[2], v[0], innerFoot, innerLower]))
            return false;

        var round = new BrepFaceId(body.Faces.Length);
        var roundLoop = new BrepLoopId(body.Loops.Length);
        var bounds = surface.ActiveSurfaceBounds;
        Point2d nearFirst = new(bounds.U.Min, bounds.V.Min), farFirst = new(bounds.U.Max, bounds.V.Min);
        Point2d farLast = new(bounds.U.Max, bounds.V.Max), nearLast = new(bounds.U.Min, bounds.V.Max);
        loops[roundLoop.Index] = new(new BrepEdgeUse[]
        {
            RoundUse(selected, false, nearFirst, farFirst), RoundUse(upperArc, false, farFirst, farLast),
            RoundUse(innerRail, true, nearLast, farLast), RoundUse(lowerArc, true, nearFirst, nearLast),
        });
        var shells = body.Shells.ToArray();
        bool? materialReverse = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reverse = Opposite(shell, stock.Wall, selected);
            if (reverse != Opposite(shell, stock.Top, upperArc) || reverse != Opposite(shell, stock.Inner, innerRail) ||
                reverse != Opposite(shell, stock.Step, lowerArc))
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                materialReverse = reverse;
            shells[i] = new(shell.Region, [.. shell.Faces, new(round, reverse)]);
        }
        if (materialReverse is not { } material)
            return false;
        faces[round.Index] = faces[round.Index].WithLoops([roundLoop], material);
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == selected || id == upperArc || body.GetAuthoredRadialUses(i) is not { } original)
                continue;
            var relocated = new BrepEdgeUseReference[original.Length];
            for (var j = 0; j < original.Length; j++)
            {
                var use = original[j];
                var owner = faces[use.Face.Index];
                var loop = loops[owner.Loops[use.LoopIndex].Index];
                var slots = Enumerable.Range(0, loop.TrimCount).Where(slot =>
                    loop.GetTrim(slot) is var trim && trim.Edge == id && trim.IsReversed == use.IsUpper).ToArray();
                if (slots is not [var slot])
                    return false;
                relocated[j] = use with { TrimIndex = slot };
            }
            radial[i] = relocated;
        }
        var candidate = new Brep(vertices, edges, loops, faces, shells, body.Regions.ToArray(), radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [innerFoot, innerLower, outerLower, innerUpper, outerUpper],
                stock.Roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, body.Regions.ToArray(), radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in restricted.Concat([selected, upperArc, backFoot, innerStep, innerRail, lowerArc]))
            if (candidate.GetRadialEdgeUses(id).Length != 2 || !candidate.TryBoundEdgeTrimGap(id, reach, out _, token))
                return false;
        token.ThrowIfCancellationRequested();
        rounded = candidate;
        return true;

        BrepEdgeId Original(BrepVertexId a, BrepVertexId b) => Enumerable.Range(0, body.Edges.Length)
            .Select(i => new BrepEdgeId(i)).Single(id => Ends(body.GetEdge(id), a, b));

        bool Clip(BrepEdgeId id, BrepVertexId vertex, BrepVertexId replacement)
        {
            var source = body.GetEdge(id);
            if (!body.TryBoundEdgeTrimGap(id, reach, out _, token) ||
                !TryClipSteppedWallLine(source, vertex, vertices[replacement.Index].Point, out var clipped) ||
                clipped.Curve is not BSplineCurve curve ||
                !ReadInnerLPrismAffineForm(source.Curve, source.Interval).TryBoundCorrespondenceGap(clipped.Interval,
                    curve, clipped.Interval, out var gap, cancellationToken: token) || gap > reach)
                return false;
            edges[id.Index] = source.StartVertex == vertex ? clipped with { StartVertex = replacement } :
                clipped with { EndVertex = replacement };
            restricted.Add(id);
            return true;
        }

        BrepEdge Segment(BrepVertexId a, BrepVertexId b) =>
            MakeEdge(new LineSegment3d(vertices[a.Index].Point, vertices[b.Index].Point).ToBSplineCurve(), a, b);

        bool WriteCycle(PlanarTaperFace owner, BrepVertexId[] outline)
        {
            var uses = new BrepEdgeUse[outline.Length];
            bool? reverse = null;
            for (var i = 0; i < outline.Length; i++)
            {
                var from = outline[i];
                var to = outline[(i + 1) % outline.Length];
                var index = Array.FindIndex(edges, edge => Ends(edge, from, to));
                if (index < 0)
                    return false;
                var id = new BrepEdgeId(index);
                var edge = edges[index];
                var reversed = edge.EndVertex == from;
                var held = owner.Uses.Where(use => use.Edge == id).ToArray();
                ICurve3d uv;
                if (id != selected && id != upperArc && held is [var original])
                {
                    var opposite = original.IsReversed != reversed;
                    if (reverse.HasValue && reverse.Value != opposite)
                        return false;
                    reverse = opposite;
                    uv = restricted.Contains(id) ? new BoundedUvCurve(original.ParameterCurve, edge.Interval) :
                        original.ParameterCurve;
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

        static bool Ends(BrepEdge edge, BrepVertexId a, BrepVertexId b) =>
            edge.StartVertex == a && edge.EndVertex == b || edge.StartVertex == b && edge.EndVertex == a;
    }

    private static bool TryClipSteppedWallLine(BrepEdge source, BrepVertexId corner, Point3d contact, out BrepEdge kept)
    {
        // A full native line is imported as a segment without auxiliary carrier metadata.
        // Bind that same basis before shortening so its intrinsic clock remains exportable.
        if (source is { Curve: LineSegment3d basis, CurveLabel: null, IsNativeBareLine: null } &&
            source.Interval == new ParameterInterval(0, 1))
            source = (source with { Curve = basis.ToBSplineCurve() }).WithNativeCarrier(true, basis);
        return TryClipInnerLPrismEdge(source, corner, contact, out kept);
    }

    private static bool Near(Point3d a, Point3d b, double tolerance) =>
        CurveGapQueries.TryBoundPointDistance(a, b, out var gap) && gap <= tolerance;
}
