// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the tangent end-face case in blend/fillet_corner/topology/end_smooth.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record TangentSeamEnd(BrepVertexId Corner, BrepFaceId Cap, BrepLoopId Loop, BrepEdgeId Diameter,
        BrepFaceId Continuation, BSplineCurve Section);

    internal static bool TryRoundBetweenTangentSeamEnds(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId made)
    {
        rounded = null;
        made = default;
        cancellationToken.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (10, 20, 12) ||
            !(selection.Radius > 8 * tolerance && double.IsFinite(selection.Radius)) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) || body.Shells.Length != 2)
            return false;
        try
        {
            var guide = body.GetEdge(selection.Edge);
            if (guide is not { CurveLabel: null, MassAttribute: null, RayTraversalIsReversed: false } ||
                guide.StartVertex is not { } start || guide.EndVertex is not { } finish ||
                !IsTangentEndLine(body, selection.Edge, tolerance))
                return false;
            var origin = body.GetVertex(start).Point;
            var end = body.GetVertex(finish).Point;
            if (!end.OffsetFrom(origin).TryNormalizeDirection(out var axis) ||
                body.GetRadialEdgeUses(selection.Edge) is not [var first, var second] || first.Face == second.Face)
                return false;
            var material = body.Shells.ToArray().Single(shell => !body.GetRegion(shell.Region).IsVoid);
            if (material.Faces.Length != body.Faces.Length || !material.WireEdges.IsEmpty)
                return false;
            var firstSide = material.Faces.ToArray().Single(use => use.Face == first.Face);
            var secondSide = material.Faces.ToArray().Single(use => use.Face == second.Face);
            if (!TryReadPlanarRoundFace(body, firstSide, tolerance, out var a) ||
                !TryReadPlanarRoundFace(body, secondSide, tolerance, out var b))
                return false;

            // The long plane continues past both corners. The four-edge slot
            // plane ends there and its vertical edges locate the existing caps.
            var (top, wall) = a.Uses.Length == 6 ? (a, b) : (b, a);
            if (top.Uses.Length != 6 || wall.Uses.Length != 4 ||
                !IsTangentEndPlane(body.GetFace(top.Id)) || !IsTangentEndPlane(body.GetFace(wall.Id)) ||
                Math.Abs(top.Inward.Dot(wall.Inward)) > AngularRoundoff ||
                Math.Abs(top.Inward.Dot(axis)) > AngularRoundoff || Math.Abs(wall.Inward.Dot(axis)) > AngularRoundoff ||
                top.Uses.Any(use => !IsTangentEndLine(body, use.Edge, tolerance)) ||
                wall.Uses.Any(use => !IsTangentEndLine(body, use.Edge, tolerance)) ||
                !TryBuildStraightBlendSection(top, wall, origin, end, axis, 1, selection.Radius, false, tolerance,
                    out var section, out var label) || label is null ||
                section is not { Degree: 2, ControlPoints.Length: 3, Weights.Length: 3 } ||
                !TryReadTangentSeamEnd(body, selection, start, top, wall, axis, section, tolerance, cancellationToken, out var near) ||
                !TryReadTangentSeamEnd(body, selection, finish, top, wall, axis.Scale(-1), section, tolerance, cancellationToken, out var far) ||
                near.Cap == far.Cap || near.Continuation == far.Continuation || near.Diameter == far.Diameter)
                return false;

            for (var i = 0; i < section.ControlPoints.Length; i++)
                if (!(section.Weights[i] > 0 && far.Section.ControlPoints[i].OffsetFrom(near.Section.ControlPoints[i]).Dot(axis) > tolerance))
                    return false;
            var clock = guide.Interval;
            var surface = new BSplineSurface(1, section.Degree, [.. near.Section.ControlPoints, .. far.Section.ControlPoints],
                [clock.Min, clock.Min, clock.Max, clock.Max], section.Knots, [.. section.Weights, .. section.Weights]);
            var bounds = surface.ActiveSurfaceBounds;
            if (!surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
                !ContainsRail(top, surface.CreateIsoCurveAtV(bounds.V.Min), tolerance) ||
                !ContainsRail(wall, surface.CreateIsoCurveAtV(bounds.V.Max), tolerance) ||
                !ClearsOpenRoundFaces(body, top.Id, wall.Id, near.Cap, far.Cap, surface, tolerance,
                    continuedSides: [near.Continuation, far.Continuation]) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !TryAssembleTangentSeamRound(body, selection.Edge, top, wall, near, far, surface, label, tolerance,
                    cancellationToken, out rounded))
                return false;
            made = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadTangentSeamEnd(Brep body, BrepEdgeRound selection, BrepVertexId corner,
        PlanarTaperFace top, PlanarTaperFace wall, Vector3d intoGuide, BSplineCurve section, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out TangentSeamEnd? end)
    {
        end = null;
        var origin = body.GetVertex(corner).Point;
        if (!TryReadTangentEndDeparture(body, top, selection.Edge, corner, out var seam, out var continuation, out var further) ||
            !TryReadTangentEndDeparture(body, wall, selection.Edge, corner, out var diameter, out var cap, out var bottom) ||
            continuation == cap || continuation == top.Id || continuation == wall.Id || cap == top.Id || cap == wall.Id ||
            !further.OffsetFrom(origin).TryNormalizeDirection(out var runOn) ||
            -runOn.Dot(intoGuide) < 1 - AngularRoundoff ||
            !bottom.OffsetFrom(origin).TryGetLengthAndDirection(out var depth, out var downward) ||
            downward.Dot(top.Inward) < 1 - AngularRoundoff || !(depth > selection.Radius + 8 * tolerance))
            return false;

        var capFace = body.GetFace(cap);
        var curved = body.GetFace(continuation);
        if (!IsTangentEndPlane(capFace) || capFace.Plane is not { } plane || capFace.Loops.Length != 1 ||
            Math.Abs(plane.Normal.Dot(intoGuide)) < 1 - AngularRoundoff ||
            Math.Abs(origin.OffsetFrom(plane.Origin).Dot(plane.Normal)) > tolerance / 8 ||
            curved is not { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null } ||
            curved.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 5, ControlPointCountV: 2 } ||
            !curved.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
            Math.Abs(cylinder.Frame.ZAxis.Dot(intoGuide)) < 1 - AngularRoundoff ||
            Math.Abs(depth - 2 * cylinder.Radius) > tolerance / 8)
            return false;

        var loopId = capFace.Loops[0];
        var capLoop = body.GetLoop(loopId);
        if (capLoop.Edges is not [var first, var second] || capLoop.TrimCount != 2 ||
            first.Edge != diameter && second.Edge != diameter)
            return false;
        var rim = body.GetEdge(first.Edge == diameter ? second.Edge : first.Edge);
        var rimId = first.Edge == diameter ? second.Edge : first.Edge;
        var diameterEdge = body.GetEdge(diameter);
        var other = diameterEdge.StartVertex == corner ? diameterEdge.EndVertex : diameterEdge.StartVertex;
        if (other is not { } opposite ||
            !(rim.StartVertex == corner && rim.EndVertex == opposite || rim.StartVertex == opposite && rim.EndVertex == corner) ||
            body.GetRadialEdgeUses(rimId) is not [var rimA, var rimB] ||
            !(rimA.Face == continuation && rimB.Face == cap || rimA.Face == cap && rimB.Face == continuation) ||
            !TryReadOpenCircle(rim, tolerance / 8, out var circle, out var sweep) ||
            Math.Abs(sweep - Math.PI) > AngularRoundoff ||
            Math.Abs(circle.Frame.ZAxis.Dot(intoGuide)) < 1 - AngularRoundoff ||
            Math.Abs(circle.Radius - cylinder.Radius) > tolerance / 8 ||
            circle.Frame.Origin.OffsetFrom(origin.Midpoint(bottom)).Length > tolerance / 8 ||
            circle.Frame.Origin.OffsetFrom(cylinder.Frame.Origin).Cross(cylinder.Frame.ZAxis).Length > tolerance / 8 ||
            rim.Curve.Evaluate(rim.Interval.Midpoint).OffsetFrom(origin).Dot(wall.Inward) > -circle.Radius / 2 ||
            !IsTangentEndLine(body, seam, tolerance) || !IsTangentEndLine(body, diameter, tolerance) ||
            diameterEdge is not { MassAttribute: null, CurveLabel: null } ||
            diameterEdge.IsNativeBareLine is true && diameterEdge.NativeLineBasis is null ||
            !body.TryBoundEdgeTrimGap(diameter, tolerance, out _, cancellationToken))
            return false;

        // The held cylinders and semicircular cap portions stay on the opposite
        // side of the slot plane. Bernstein hulls also bound each cylinder to
        // the far side of this end station.
        var vertex = new RoundedVector3d(origin);
        var y = new RoundedVector3d(wall.Inward);
        var x = new RoundedVector3d(intoGuide);
        foreach (var point in curved.Surface.ControlPoints)
        {
            var displacement = new RoundedVector3d(point) - vertex;
            if (displacement.Dot(y).High > tolerance / 8 || displacement.Dot(x).High > tolerance / 8)
                return false;
        }
        var axisDot = intoGuide.Dot(plane.Normal);
        var controls = section.ControlPoints.ToArray();
        var z = new RoundedVector3d(top.Inward);
        for (var i = 0; i < controls.Length; i++)
        {
            controls[i] = controls[i].Along(intoGuide, plane.Origin.OffsetFrom(controls[i]).Dot(plane.Normal) / axisDot);
            var displacement = new RoundedVector3d(controls[i]) - vertex;
            var width = displacement.Dot(y);
            var height = displacement.Dot(z);
            if (width.Low < -tolerance / 8 || height.Low < -tolerance / 8 ||
                width.High > selection.Radius + tolerance / 8 || height.High > selection.Radius + tolerance / 8)
                return false;
        }
        if (controls[0].OffsetFrom(origin.Along(wall.Inward, selection.Radius)).Length > tolerance / 8 ||
            controls[^1].OffsetFrom(origin.Along(top.Inward, selection.Radius)).Length > tolerance / 8)
            return false;
        end = new(corner, cap, loopId, diameter, continuation, new(section.Degree, controls, section.Knots, section.Weights));
        return true;
    }

    private static bool TryReadTangentEndDeparture(Brep body, PlanarTaperFace owner, BrepEdgeId guide, BrepVertexId vertex,
        out BrepEdgeId departure, out BrepFaceId opposite, out Point3d end)
    {
        departure = default;
        opposite = default;
        end = default;
        BrepEdgeId? found = null;
        foreach (var use in owner.Uses)
        {
            if (use.Edge == guide)
                continue;
            var edge = body.GetEdge(use.Edge);
            var other = edge.StartVertex == vertex ? edge.EndVertex : edge.EndVertex == vertex ? edge.StartVertex : null;
            if (other is not { } id)
                continue;
            if (found is not null)
                return false;
            found = use.Edge;
            end = body.GetVertex(id).Point;
        }
        if (found is not { } edgeId || body.GetRadialEdgeUses(edgeId) is not [var first, var second] ||
            first.Face == second.Face || first.Face != owner.Id && second.Face != owner.Id)
            return false;
        departure = edgeId;
        opposite = first.Face == owner.Id ? second.Face : first.Face;
        return true;
    }

    private static bool IsTangentEndLine(Brep body, BrepEdgeId id, double tolerance)
    {
        var edge = body.GetEdge(id);
        return edge.Curve is LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true } &&
            edge.StartVertex is { } a && edge.EndVertex is { } b &&
            FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance / 8);
    }

    private static bool IsTangentEndPlane(BrepFace face) =>
        face is { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null };

    private static bool TryAssembleTangentSeamRound(Brep body, BrepEdgeId guide, PlanarTaperFace top, PlanarTaperFace wall,
        TangentSeamEnd near, TangentSeamEnd far, BSplineSurface surface, CylinderFaceLabel label, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var start = body.Vertices.Length;
        var edgeCount = body.Edges.Length;
        var nearTop = new BrepVertexId(start);
        var nearWall = new BrepVertexId(start + 1);
        var farTop = new BrepVertexId(start + 2);
        var farWall = new BrepVertexId(start + 3);
        var wallRail = new BrepEdgeId(edgeCount);
        var nearLink = new BrepEdgeId(edgeCount + 1);
        var farLink = new BrepEdgeId(edgeCount + 2);
        var nearArc = new BrepEdgeId(edgeCount + 3);
        var farArc = new BrepEdgeId(edgeCount + 4);
        var roundId = new BrepFaceId(body.Faces.Length);
        var roundLoop = new BrepLoopId(body.Loops.Length);
        var bounds = surface.ActiveSurfaceBounds;
        BrepVertex[] vertices = [.. body.Vertices, new(near.Section.ControlPoints[0]), new(near.Section.ControlPoints[^1]),
            new(far.Section.ControlPoints[0]), new(far.Section.ControlPoints[^1])];
        var edges = new BrepEdge[edgeCount + 5];
        body.Edges.CopyTo(edges);
        edges[guide.Index] = MakeEdge(surface.CreateIsoCurveAtV(bounds.V.Min), nearTop, farTop);
        edges[wallRail.Index] = MakeEdge(surface.CreateIsoCurveAtV(bounds.V.Max), nearWall, farWall);
        edges[nearArc.Index] = MakeEdge(near.Section, nearTop, nearWall);
        edges[farArc.Index] = MakeEdge(far.Section, farTop, farWall);
        edges[nearLink.Index] = MakeLink(near.Corner, nearTop);
        edges[farLink.Index] = MakeLink(far.Corner, farTop);
        if (!ClipDiameter(near, nearWall) || !ClipDiameter(far, farWall))
            return false;

        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        var faces = new BrepFace[body.Faces.Length + 1];
        body.Faces.CopyTo(faces);
        var slots = new Dictionary<BrepLoopId, int[]>();
        EditLoop(top.Loop, use => use.Edge != guide ? [use] : use.IsReversed
            ? [OnPlane(top.Id, farLink, false), OnPlane(top.Id, guide, true), OnPlane(top.Id, nearLink, true)]
            : [OnPlane(top.Id, nearLink, false), OnPlane(top.Id, guide, false), OnPlane(top.Id, farLink, true)]);
        EditLoop(wall.Loop, use => use.Edge == guide ? [OnPlane(wall.Id, wallRail, use.IsReversed)] :
            use.Edge == near.Diameter || use.Edge == far.Diameter ? [Held(use)] : [use]);
        ExtendCap(near, nearLink, nearArc);
        ExtendCap(far, farLink, farArc);
        loops[roundLoop.Index] = new(new BrepEdgeUse[]
        {
            RoundUse(guide, false, bounds.Min, new(bounds.U.Max, bounds.V.Min)),
            RoundUse(farArc, false, new(bounds.U.Max, bounds.V.Min), bounds.Max),
            RoundUse(wallRail, true, new(bounds.U.Min, bounds.V.Max), bounds.Max),
            RoundUse(nearArc, true, bounds.Min, new(bounds.U.Min, bounds.V.Max)),
        });

        var shells = body.Shells.ToArray();
        bool? primary = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            if (shell.Vertex is not null || !shell.WireEdges.IsEmpty || shell.Faces.Length != body.Faces.Length)
                return false;
            var flip = OppositeRound(shell, top.Id, guide);
            if (flip != OppositeRound(shell, wall.Id, wallRail) || flip != OppositeRound(shell, near.Cap, nearArc) ||
                flip != OppositeRound(shell, far.Cap, farArc))
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                primary = flip;
            shells[i] = new(shell.Region, [.. shell.Faces, new(roundId, flip)]);
        }
        if (primary is not { } reversed)
            return false;
        faces[roundId.Index] = new(surface, [roundLoop], reversed, surfaceLabel: label);

        var radials = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < edgeCount; i++)
        {
            if (i == guide.Index || body.GetAuthoredRadialUses(i) is not { } cycle)
                continue;
            radials[i] = Array.ConvertAll(cycle, use =>
            {
                var loop = body.GetFace(use.Face).Loops[use.LoopIndex];
                return slots.TryGetValue(loop, out var moved) ? use with { TrimIndex = moved[use.TrimIndex] } : use;
            });
        }

        var candidate = new Brep(vertices, edges, loops, faces, shells, body.Regions.ToArray(), radials, tolerance: body.Tolerance);
        var full = candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (!full.IsValid)
        {
            if (!TryCoverNewTwoCylinderContacts(candidate, full, start, tolerance, cancellationToken, out var covered) ||
                !covered.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            candidate = covered;
        }
        if (!candidate.IsManifoldSolid || !candidate.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;
        foreach (var edge in new[] { guide, wallRail, near.Diameter, far.Diameter, nearLink, farLink, nearArc, farArc })
            if (!candidate.TryBoundEdgeTrimGap(edge, tolerance, out _, cancellationToken))
                return false;

        rounded = candidate;
        return true;

        bool ClipDiameter(TangentSeamEnd site, BrepVertexId replacement)
        {
            var source = body.GetEdge(site.Diameter);
            if (!TryClipInnerLPrismEdge(source, site.Corner, vertices[replacement.Index].Point, out var clipped))
                return false;
            var original = ReadInnerLPrismAffineForm(source.Curve, source.Interval);
            if (clipped.Curve is not BSplineCurve form ||
                !original.TryBoundCorrespondenceGap(clipped.Interval, form, clipped.Interval, out var gap,
                    cancellationToken: cancellationToken) || !(gap <= tolerance / 8))
                return false;
            edges[site.Diameter.Index] = source.StartVertex == site.Corner
                ? clipped with { StartVertex = replacement }
                : clipped with { EndVertex = replacement };
            return true;
        }

        void ExtendCap(TangentSeamEnd site, BrepEdgeId link, BrepEdgeId arc)
        {
            var old = body.GetFace(site.Cap);
            var domain = old.Surface.ActiveSurfaceBounds;
            foreach (var point in site.Section.ControlPoints)
                domain = domain.Include(old.Plane!.GetParameters(point));
            faces[site.Cap.Index] = new BrepFace(old.Plane!, domain, old.Loops.ToArray(), old.FirstSideIsReversed, old.MassAttribute)
                .WithTolerance(old.Tolerance);

            EditLoop(site.Loop, use =>
            {
                if (use.Edge != site.Diameter)
                    return [use];
                var edge = body.GetEdge(use.Edge);
                var fromCorner = (use.IsReversed ? edge.EndVertex : edge.StartVertex) == site.Corner;
                return fromCorner
                    ? [OnPlane(site.Cap, link, false), OnPlane(site.Cap, arc, false), Held(use)]
                    : [Held(use), OnPlane(site.Cap, arc, true), OnPlane(site.Cap, link, true)];
            });
        }

        void EditLoop(BrepLoopId id, Func<BrepEdgeUse, BrepEdgeUse[]> edit)
        {
            var prior = body.GetLoop(id).Edges;
            var current = new List<BrepEdgeUse>(prior.Length + 2);
            var positions = new int[prior.Length];
            for (var i = 0; i < prior.Length; i++)
            {
                var old = prior[i];
                var changes = edit(old);
                positions[i] = current.Count + Array.FindIndex(changes, use => use.Edge == old.Edge);
                current.AddRange(changes);
            }
            slots.Add(id, positions);
            loops[id.Index] = new(current.ToArray());
        }

        BrepEdgeUse Held(BrepEdgeUse use) => use with
        {
            ParameterCurve = new BoundedUvCurve(use.ParameterCurve, edges[use.Edge.Index].Interval),
        };

        BrepEdgeUse OnPlane(BrepFaceId face, BrepEdgeId id, bool reverse)
        {
            var curve = (BSplineCurve)edges[id.Index].Curve;
            var plane = body.GetFace(face).Plane!;
            var ownerDomain = faces[face.Index].Surface.ActiveSurfaceBounds;
            var uv = Array.ConvertAll(curve.ControlPoints.ToArray(), point => ownerDomain.Clamp(plane.GetParameters(point)));
            if (curve.Weights.IsEmpty)
                return new(id, reverse, new BSplineCurve2d(curve.Degree, uv, curve.Knots));
            var homogeneous = new HomogeneousPoint2d[uv.Length];
            for (var i = 0; i < uv.Length; i++)
            {
                var weight = curve.Weights[i];
                homogeneous[i] = new(new Vector2d(uv[i].X * weight, uv[i].Y * weight), weight);
            }
            return new(id, reverse, new HomogeneousBSplineCurve2d(curve.Degree, homogeneous, curve.Knots));
        }

        BrepEdgeUse RoundUse(BrepEdgeId id, bool reverse, Point2d a, Point2d b)
        {
            var clock = edges[id.Index].Interval;
            return new(id, reverse, new BSplineCurve2d(1, [a, b], [clock.Min, clock.Min, clock.Max, clock.Max]));
        }

        bool OppositeRound(BrepShell shell, BrepFaceId owner, BrepEdgeId edge)
        {
            var side = shell.Faces.ToArray().Single(use => use.Face == owner);
            var ownerLoop = body.GetFace(owner).Loops[0];
            return (side.IsReversed ^ Direction(ownerLoop, edge)) == Direction(roundLoop, edge);
        }

        bool Direction(BrepLoopId id, BrepEdgeId edge) => loops[id.Index].Edges.ToArray().Single(use => use.Edge == edge).IsReversed;

        BrepEdge MakeLink(BrepVertexId a, BrepVertexId b) =>
            MakeEdge(new LineSegment3d(vertices[a.Index].Point, vertices[b.Index].Point).ToBSplineCurve(), a, b);

        static BrepEdge MakeEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);
    }
}
