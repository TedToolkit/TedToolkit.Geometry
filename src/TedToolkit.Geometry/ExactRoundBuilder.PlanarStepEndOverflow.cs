// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_solver/p5/end_sections_fit.rs and tests/round_end_past_side_edge.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundPlanarStepEndOverflow(Brep body, BrepEdgeId guide, double radius, double tolerance,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace, CancellationToken cancellationToken = default) =>
        TryRoundPlanarStepEnd(body, guide, radius, tolerance, allowFitting: false, out rounded, out roundFace, cancellationToken);

    internal static bool TryRoundSelectedPlanarStepEnd(Brep body, BrepEdgeId guide, double radius, double tolerance,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace, CancellationToken cancellationToken) =>
        TryRoundPlanarStepEnd(body, guide, radius, tolerance, allowFitting: true, out rounded, out roundFace, cancellationToken);

    private static bool TryRoundPlanarStepEnd(Brep body, BrepEdgeId guide, double radius, double tolerance, bool allowFitting,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace, CancellationToken cancellationToken)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (8, 18, 12, 8))
            return false;
        try
        {
            if (!TryReadPlanarStepEnd(body, guide, radius, Math.Min(body.Tolerance, tolerance), allowFitting, cancellationToken, out var stock))
                return false;
            var assembled = radius > stock.StepHeight
                ? TryAssemblePlanarStepEnd(body, guide, stock, radius, tolerance, cancellationToken, out rounded)
                : TryAssembleFittingPlanarStepEnd(body, guide, stock, radius, tolerance, cancellationToken, out rounded);
            if (!assembled || rounded is null)
                return false;
            cancellationToken.ThrowIfCancellationRequested();
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private sealed record PlanarStepEndStock(PlanarTaperFace Front, PlanarTaperFace Roof, PlanarTaperFace LowerRoof,
        PlanarTaperCap Far, PlanarTaperCap Near, BrepVertexId[] FrontVertices, BrepVertexId[] BackVertices,
        Vector3d GuideDirection, double StepHeight, double Roundoff, PlanarTaperFace[] Faces);

    private static bool TryReadPlanarStepEnd(Brep body, BrepEdgeId guide, double radius, double tolerance, bool allowFitting,
        CancellationToken token, [NotNullWhen(true)] out PlanarStepEndStock? result)
    {
        result = null;
        if (!(tolerance > 0) || !TryReadTaperFaces(body, tolerance, out var faces) ||
            body.GetRadialEdgeUses(guide) is not [var a, var b] ||
            body.GetEdge(guide) is not { StartVertex: { } start, EndVertex: { } end })
            return false;
        foreach (var face in body.Faces)
            if (face is not { Plane: not null, SurfaceLabel: null, MassAttribute: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null })
                return false;
        foreach (var vertex in body.Vertices)
            if (vertex.MassAttribute is not null)
                return false;
        foreach (var edge in body.Edges)
            if (edge.CurveLabel is not null || edge.MassAttribute is not null)
                return false;

        var (front, roof) = (faces[a.Face.Index], faces[b.Face.Index]);
        if (front.Uses.Length != 6)
            (front, roof) = (roof, front);
        if (front.Uses.Length != 6 || roof.Uses.Length != 4 ||
            !TryReadPlanarRoundCap(body, faces, front, roof, guide, start, out var far) ||
            !TryReadPlanarRoundCap(body, faces, front, roof, guide, end, out var near))
            return false;
        if (far.FirstEnd.OffsetFrom(Point(start)).Dot(roof.Inward) < near.FirstEnd.OffsetFrom(Point(end)).Dot(roof.Inward))
            (start, end, far, near) = (end, start, near, far);

        var origin = Point(start);
        var last = Point(end);
        var across = front.Inward;
        var depth = roof.Inward;
        if (!last.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var along) ||
            Math.Abs(along.Dot(across)) > AngularRoundoff || Math.Abs(along.Dot(depth)) > AngularRoundoff ||
            Math.Abs(across.Dot(depth)) > AngularRoundoff || far.Face.Id == near.Face.Id ||
            far.Face.Inward.Add(near.Face.Inward).Length > AngularRoundoff || far.Face.Inward.Dot(along) < .5 ||
            Math.Abs(far.Face.Inward.Dot(across)) > AngularRoundoff ||
            ReadOpenRoundSide(front, roof, far.FirstEnd, far.SecondEnd, origin) != 1 ||
            ReadOpenRoundSide(front, roof, near.FirstEnd, near.SecondEnd, last) != 1)
            return false;

        var height = near.FirstEnd.OffsetFrom(last).Dot(depth);
        var totalDepth = far.FirstEnd.OffsetFrom(origin).Dot(depth);
        var width = far.SecondEnd.OffsetFrom(origin).Dot(across);
        var lowEnd = far.Face.Inward.Dot(along);
        var slope = -far.Face.Inward.Dot(depth) / lowEnd;
        var roundoff = Math.Min(tolerance / 16, Math.Max(1, body.Vertices.ToArray().Max(v =>
            Math.Max(v.Point.MaximumMagnitude, v.Point.OffsetFrom(origin).Length))) * CertifiedGeometry.Gamma(256));
        var room = 8 * Math.Max(tolerance, roundoff);
        var heightDifference = radius - height;
        if (!(height > room && length > room && (heightDifference > room || allowFitting && heightDifference < -room) &&
              Math.Min(totalDepth, width) - radius > room && double.IsFinite(roundoff)))
            return false;

        // The selected edge must run from the full-depth cap to the short riser of a six-sided profile.
        var outline = new BrepVertexId[6];
        var rim = Array.FindIndex(front.Uses, use => use.Edge == guide);
        if (rim < 0)
            return false;
        var forward = Beginning(front.Uses[rim]) == start;
        for (var i = 0; i < outline.Length; i++)
        {
            var use = front.Uses[(rim + (forward ? i : 6 - i)) % 6];
            var edge = body.GetEdge(use.Edge);
            outline[i] = (use.IsReversed == forward ? edge.EndVertex : edge.StartVertex)!.Value;
        }
        var stepRun = Point(outline[3]).OffsetFrom(Point(outline[2])).Dot(along);
        if (!(stepRun > room) || outline[0] != start || outline[1] != end)
            return false;
        Point3d At(double u, double w) => origin.Along(along, u + slope * w).Along(depth, w);
        Point3d[] expected = [origin, last, At(length, height), At(length + stepRun, height),
            At(length + stepRun, totalDepth), At(0, totalDepth)];
        var back = new BrepVertexId[6];
        var used = outline.ToHashSet();
        if (used.Count != outline.Length)
            return false;
        for (var i = 0; i < outline.Length; i++)
        {
            if (!Near(Point(outline[i]), expected[i], roundoff))
                return false;
            var opposite = expected[i].Along(across, width);
            var matches = Enumerable.Range(0, body.Vertices.Length).Select(index => new BrepVertexId(index))
                .Where(id => Near(Point(id), opposite, roundoff)).ToArray();
            if (matches is not [var match] || !used.Add(match))
                return false;
            back[i] = match;
        }

        if (!Near(far.SecondEnd, Point(back[0]), roundoff) || !Near(near.SecondEnd, Point(back[1]), roundoff) ||
            FindOwner(back) is not { } backFace || backFace.Id == front.Id ||
            FindOwner([outline[0], outline[1], back[1], back[0]])?.Id != roof.Id ||
            FindOwner([outline[1], outline[2], back[2], back[1]])?.Id != near.Face.Id ||
            FindOwner([outline[5], outline[0], back[0], back[5]])?.Id != far.Face.Id ||
            FindOwner([outline[2], outline[3], back[3], back[2]]) is not { } lower ||
            FindOwner([outline[3], outline[4], back[4], back[3]]) is null ||
            FindOwner([outline[4], outline[5], back[5], back[4]]) is null ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = new(front, roof, lower, far, near, outline, back, along, height, roundoff, faces);
        return true;

        Point3d Point(BrepVertexId id) => body.GetVertex(id).Point;
        BrepVertexId? Beginning(BrepEdgeUse use) => use.IsReversed ? body.GetEdge(use.Edge).EndVertex : body.GetEdge(use.Edge).StartVertex;
        PlanarTaperFace? FindOwner(BrepVertexId[] vertices) => faces.SingleOrDefault(face =>
            face.Corners.Length == vertices.Length && vertices.All(id => face.Corners.Contains(Point(id))));
    }

    private static bool TryAssembleFittingPlanarStepEnd(Brep body, BrepEdgeId guide, PlanarStepEndStock stock,
        double radius, double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var selected = body.GetEdge(guide);
        if (selected.StartVertex is not { } first || selected.EndVertex is not { } last)
            return false;
        // The stock identifies the tall and short caps independently of the edge clock.
        // Keep the original edge direction so the existing trim occurrences retain their orientation.
        var forward = first == stock.FrontVertices[0];
        var (startCap, endCap) = forward ? (stock.Far, stock.Near) : (stock.Near, stock.Far);
        var direction = forward ? stock.GuideDirection : stock.GuideDirection.Scale(-1);
        foreach (var id in InnerLPrismEndEdges(stock.Far, stock.Near))
        {
            token.ThrowIfCancellationRequested();
            if (!body.TryBoundEdgeTrimGap(id, tolerance, out _, token))
                return false;
        }
        if (!TryCompletePlanarOpenBlend(body, guide, first, last, stock.Faces, stock.Front, stock.Roof, startCap, endCap,
                direction, side: 1, size: radius, chamfer: false, tolerance, preserveShortenedForms: true,
                clipAuthoredClocks: true, token, out var assembled))
            return false;

        var radial = new BrepEdgeUseReference[]?[assembled.Edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (id == guide || body.GetAuthoredRadialUses(i) is not { } uses)
                continue;
            var edited = assembled.GetRadialEdgeUses(id).ToArray();
            radial[i] = Array.ConvertAll(uses, use => edited.Single(item =>
                item.Face == use.Face && item.LoopIndex == use.LoopIndex && item.IsUpper == use.IsUpper));
        }

        var vertices = assembled.Vertices.ToArray();
        var edges = assembled.Edges.ToArray();
        var loops = assembled.Loops.ToArray();
        var faces = assembled.Faces.ToArray();
        var shells = assembled.Shells.ToArray();
        var regions = assembled.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        var nextVertex = body.Vertices.Length;
        if (!TryCoverTaperedWedgeRoundoff(candidate, [first, last, new(nextVertex), new(nextVertex + 1)], stock.Roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        return true;
    }

    private static bool TryAssemblePlanarStepEnd(Brep body, BrepEdgeId guide, PlanarStepEndStock stock, double radius,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        token.ThrowIfCancellationRequested();
        var v = stock.FrontVertices;
        var back = stock.BackVertices;
        var farCorner = body.GetVertex(v[0]).Point;
        var nearCorner = body.GetVertex(v[1]).Point;
        var axis = stock.GuideDirection;
        if (!TryBuildStraightBlendSection(stock.Front, stock.Roof, farCorner, nearCorner, axis, 1, radius, false,
                tolerance, out var section, out var label) || label is null)
            return false;

        // The rail meets the unbounded terminal plane at a station outside the short side edge.
        var far = CutOpenRoundEnd(section, axis, stock.Far, farCorner);
        var near = CutOpenRoundEnd(section, axis, stock.Near, nearCorner);
        var lowerPoint = body.GetVertex(v[2]).Point;
        if (!IsOnSegment(far.ControlPoints[0], farCorner, stock.Far.FirstEnd, tolerance) ||
            !IsOnSegment(far.ControlPoints[^1], farCorner, stock.Far.SecondEnd, tolerance) ||
            !IsOnSegment(near.ControlPoints[^1], nearCorner, stock.Near.SecondEnd, tolerance) ||
            near.ControlPoints[0].OffsetFrom(lowerPoint).Dot(stock.Roof.Inward) <= 8 * tolerance ||
            near.IntersectPlane(new Plane3d(lowerPoint, stock.LowerRoof.Inward)) is not
                [{ IsRange: false, Parameters.Min: var crossing }] ||
            !(near.DomainStart < crossing && crossing < near.DomainEnd))
            return false;
        var atLip = near.Evaluate(crossing);
        var lipBack = body.GetVertex(back[2]).Point;
        var offset = radius - stock.StepHeight;
        var expectedLip = radius - Math.Sqrt((radius - offset) * (radius + offset));
        if (!IsOnSegment(atLip, lowerPoint, lipBack, tolerance) ||
            !Near(atLip, lowerPoint.Along(stock.Front.Inward, expectedLip), tolerance / 8))
            return false;

        var surface = new BSplineSurface(1, section.Degree, [.. far.ControlPoints, .. near.ControlPoints],
            [0, 0, 1, 1], section.Knots, [.. section.Weights, .. section.Weights]);
        if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
            return false;
        var from = near.DomainStart;
        var to = near.DomainEnd;
        var c = new BrepVertexId(body.Vertices.Length);
        var d = new BrepVertexId(c.Index + 1);
        var lip = new BrepVertexId(c.Index + 2);
        BrepVertex[] vertices = [.. body.Vertices, new(far.ControlPoints[^1]), new(near.ControlPoints[^1]), new(atLip)];
        vertices[v[0].Index] = new(far.ControlPoints[0]);
        vertices[v[1].Index] = new(near.ControlPoints[0]);

        var originalLip = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => Connects(body.GetEdge(id), v[2], back[2]));
        var splitLip = new BrepEdgeId(body.Edges.Length);
        var topRail = new BrepEdgeId(splitLip.Index + 1);
        var farRib = new BrepEdgeId(splitLip.Index + 2);
        var nearRib = new BrepEdgeId(splitLip.Index + 3);
        var overflowRib = new BrepEdgeId(splitLip.Index + 4);
        var overflowSide = stock.Near.FirstEdge;
        var edges = new BrepEdge[body.Edges.Length + 5];
        body.Edges.CopyTo(edges);
        var edited = new HashSet<BrepEdgeId> { guide, overflowSide, splitLip, topRail, farRib, nearRib, overflowRib };
        if (!Clip(stock.Far.FirstEdge, v[0], v[0], stock.Far.FirstEdge) ||
            !Clip(stock.Far.SecondEdge, v[0], c, stock.Far.SecondEdge) ||
            !Clip(stock.Near.SecondEdge, v[1], d, stock.Near.SecondEdge) ||
            !Clip(originalLip, v[2], lip, originalLip) || !Clip(originalLip, back[2], lip, splitLip))
            return false;
        edges[guide.Index] = Edge(surface.CreateIsoCurveAtV(from), v[0], v[1]);
        edges[overflowSide.Index] = Edge(new LineSegment3d(vertices[v[1].Index].Point, lowerPoint).ToBSplineCurve(), v[1], v[2]);
        edges[topRail.Index] = Edge(surface.CreateIsoCurveAtV(to), c, d);
        edges[farRib.Index] = Edge(far, v[0], c);
        edges[nearRib.Index] = Edge(near.Extract(new(crossing, to)), lip, d);
        edges[overflowRib.Index] = Edge(near.Extract(new(from, crossing)), v[1], lip);

        var cylinder = new BrepFaceId(body.Faces.Length);
        var overflow = new BrepFaceId(cylinder.Index + 1);
        var cylinderLoop = new BrepLoopId(body.Loops.Length);
        var overflowLoop = new BrepLoopId(cylinderLoop.Index + 1);
        var loops = new BrepLoop[body.Loops.Length + 2];
        body.Loops.CopyTo(loops);
        if (!WriteOwner(stock.Front, v) || !WriteOwner(stock.Roof, [c, d, back[1], back[0]]) ||
            !WriteOwner(stock.Far.Face, [v[5], v[0], c, back[0], back[5]]) ||
            !WriteOwner(stock.Near.Face, [d, lip, back[2], back[1]]) ||
            !WriteOwner(stock.LowerRoof, [v[2], lip, back[2], back[3], v[3]]))
            return false;

        loops[cylinderLoop.Index] = new(new BrepEdgeUse[]
        {
            RoundUse(guide, false, new(0, from), new(1, from)),
            RoundUse(overflowRib, false, new(1, from), new(1, crossing)),
            RoundUse(nearRib, false, new(1, crossing), new(1, to)),
            RoundUse(topRail, true, new(0, to), new(1, to)),
            RoundUse(farRib, true, new(0, from), new(0, to)),
        });
        var owner = body.GetFace(stock.Near.Face.Id);
        var plane = owner.Plane!;
        var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
        foreach (var point in ((BSplineCurve)edges[overflowRib.Index].Curve).ControlPoints)
            domain = domain.Include(plane.GetParameters(point));
        var cap = new BrepFace(plane, domain, [overflowLoop]);
        BrepVertexId[] overflowVertices = [v[1], lip, v[2]];
        if (atLip.OffsetFrom(vertices[v[1].Index].Point).Cross(lowerPoint.OffsetFrom(vertices[v[1].Index].Point)).Dot(plane.Normal) < 0)
            Array.Reverse(overflowVertices);
        loops[overflowLoop.Index] = new(Enumerable.Range(0, overflowVertices.Length).Select(i =>
            ProjectUse(cap, overflowVertices[i], overflowVertices[(i + 1) % overflowVertices.Length], [])).ToArray());

        var shells = body.Shells.ToArray();
        bool? materialCylinder = null, materialCap = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var roundReverse = Opposite(shell, stock.Front, guide, cylinderLoop);
            var capReverse = Opposite(shell, stock.Front, overflowSide, overflowLoop);
            if (roundReverse != Opposite(shell, stock.Roof, topRail, cylinderLoop) ||
                roundReverse != Opposite(shell, stock.Far.Face, farRib, cylinderLoop) ||
                roundReverse != Opposite(shell, stock.Near.Face, nearRib, cylinderLoop) ||
                capReverse != Opposite(shell, stock.LowerRoof, splitLip, overflowLoop) ||
                Direction(roundReverse, cylinderLoop, overflowRib) == Direction(capReverse, overflowLoop, overflowRib))
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                (materialCylinder, materialCap) = (roundReverse, capReverse);
            shells[i] = new(shell.Region, [.. shell.Faces, new(cylinder, roundReverse), new(overflow, capReverse)]);
        }
        if (materialCylinder is not { } bandSide || materialCap is not { } capSide)
            return false;
        BrepFace[] faces = [.. body.Faces, new(surface, [cylinderLoop], bandSide, surfaceLabel: label),
            cap.WithLoops([overflowLoop], capSide)];
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var edge = new BrepEdgeId(i);
            if (edge == guide || edge == overflowSide || body.GetAuthoredRadialUses(i) is not { } old)
                continue;
            radial[i] = Array.ConvertAll(old, use =>
            {
                var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                var slot = Enumerable.Range(0, loop.TrimCount).Single(index =>
                    loop.GetTrim(index).Edge == edge && loop.GetTrim(index).IsReversed == use.IsUpper);
                return use with { TrimIndex = slot };
            });
        }
        var regions = body.Regions.ToArray();
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [v[0], v[1], c, d, lip], stock.Roundoff, out var covered))
            return false;
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in edited)
        {
            token.ThrowIfCancellationRequested();
            if (candidate.GetRadialEdgeUses(id).Length != 2 || !candidate.TryBoundEdgeTrimGap(id, tolerance, out _, token))
                return false;
        }
        result = candidate;
        return true;

        bool Clip(BrepEdgeId id, BrepVertexId removed, BrepVertexId replacement, BrepEdgeId destination)
        {
            var edge = body.GetEdge(id);
            if (!body.TryBoundEdgeTrimGap(id, tolerance, out _, token) ||
                !TryClipSteppedWallLine(edge, removed, vertices[replacement.Index].Point, out var clipped) ||
                clipped.Curve is not BSplineCurve form || !ReadInnerLPrismAffineForm(edge.Curve, edge.Interval)
                    .TryBoundCorrespondenceGap(clipped.Interval, form, clipped.Interval, out var gap, cancellationToken: token) || gap > tolerance)
                return false;
            edges[destination.Index] = edge.StartVertex == removed ? clipped with { StartVertex = replacement } :
                clipped with { EndVertex = replacement };
            edited.Add(destination);
            return true;
        }

        bool WriteOwner(PlanarTaperFace face, BrepVertexId[] polygon)
        {
            var ownerFace = body.GetFace(face.Id);
            var uses = Enumerable.Range(0, polygon.Length).Select(i =>
                ProjectUse(ownerFace, polygon[i], polygon[(i + 1) % polygon.Length], face.Uses)).ToArray();
            var senses = uses.Where(use => !edited.Contains(use.Edge)).Join(face.Uses, use => use.Edge, use => use.Edge,
                (use, old) => use.IsReversed != old.IsReversed).Distinct().ToArray();
            if (senses is not [var reverse])
                return false;
            if (reverse)
            {
                Array.Reverse(uses);
                for (var i = 0; i < uses.Length; i++)
                    uses[i] = uses[i] with { IsReversed = !uses[i].IsReversed };
            }
            loops[face.Loop.Index] = new(uses);
            return true;
        }

        BrepEdgeUse ProjectUse(BrepFace ownerFace, BrepVertexId fromVertex, BrepVertexId toVertex, BrepEdgeUse[] original)
        {
            var index = Array.FindIndex(edges, edge => Connects(edge, fromVertex, toVertex));
            if (index < 0)
                throw new InvalidOperationException("The step round has a missing boundary edge.");
            var id = new BrepEdgeId(index);
            var edge = edges[id.Index];
            foreach (var old in original)
                if (old.Edge == id && !edited.Contains(id))
                    return old with { IsReversed = edge.EndVertex == fromVertex };
            return new(id, edge.EndVertex == fromVertex, ProjectPlane(ownerFace, edge));
        }

        BrepEdgeUse RoundUse(BrepEdgeId edge, bool reverse, Point2d first, Point2d last)
        {
            var range = edges[edge.Index].Interval;
            return new(edge, reverse, new BSplineCurve2d(1, [first, last], [range.Min, range.Min, range.Max, range.Max]));
        }

        bool Opposite(BrepShell shell, PlanarTaperFace face, BrepEdgeId edge, BrepLoopId loop) =>
            Direction(shell.Faces.ToArray().Single(use => use.Face == face.Id).IsReversed, face.Loop, edge) == Direction(false, loop, edge);

        bool Direction(bool reverse, BrepLoopId loop, BrepEdgeId edge) =>
            reverse ^ loops[loop.Index].Edges.ToArray().Single(use => use.Edge == edge).IsReversed;

        static BrepEdge Edge(BSplineCurve curve, BrepVertexId start, BrepVertexId end) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), start, end);

        static bool Connects(BrepEdge edge, BrepVertexId a, BrepVertexId b) =>
            edge.StartVertex == a && edge.EndVertex == b || edge.StartVertex == b && edge.EndVertex == a;
    }
}
