// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Builds the first convex round in solidcore-ops/tests/blend.rs::stair_twin_rolled.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record ThreeEdgeStairSide(BrepEdgeId Id, BSplineCurve Curve, BSplineCurve RailTrim, BSplineCurve CapTrim, bool Extends)
    {
        public ParameterInterval Clock => new(Curve.DomainStart, Curve.DomainEnd);
    }

    private sealed record ThreeEdgeStairEnd(OpenRoundEnd End, ThreeEdgeStairSide Top, ThreeEdgeStairSide Wall);

    internal static bool TryRoundThreeEdgeStairFirst(Brep body, BrepEdgeRound round, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId added)
    {
        result = null;
        added = default;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (8, 18, 12, 8) ||
            (uint)round.Edge.Index >= (uint)body.Edges.Length ||
            !(double.IsFinite(tolerance) && tolerance > 0 && double.IsFinite(round.Radius) && round.Radius > tolerance))
            return false;

        try
        {
            var reach = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
                Math.Max(1, body.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude))));
            var edge = body.GetEdge(round.Edge);
            if (!(reach > 0) || !TryReadTaperFaces(body, reach, out var planar) ||
                edge is not { StartVertex: { } start, EndVertex: { } end, MassAttribute: null } || start == end ||
                body.GetVertex(start).MassAttribute is not null || body.GetVertex(end).MassAttribute is not null ||
                body.GetRadialEdgeUses(round.Edge) is not [var first, var second] || first.Face == second.Face ||
                body.GetEdgeConvexityAtVertex(round.Edge, start, 1e-6) is not true ||
                body.GetEdgeConvexityAtVertex(round.Edge, end, 1e-6) is not true)
                return false;

            var top = planar[first.Face.Index];
            var wall = planar[second.Face.Index];
            if (!TryReadPlanarRoundCap(body, planar, top, wall, round.Edge, start, out var startCap) ||
                !TryReadPlanarRoundCap(body, planar, top, wall, round.Edge, end, out var endCap) ||
                startCap.Face.Id == endCap.Face.Id)
                return false;
            var startRoles = ReadRoles(startCap, start);
            var endRoles = ReadRoles(endCap, end);
            if (startRoles is not (true, true) && endRoles is not (true, true))
                return false;
            var nearFirst = startRoles is not (true, true);
            var nearRoles = nearFirst ? startRoles : endRoles;
            if (nearRoles is not ((false, true) or (true, false)))
                return false;
            if (nearRoles is (true, false))
            {
                (top, wall) = (wall, top);
                startCap = Swap(startCap);
                endCap = Swap(endCap);
            }
            var near = nearFirst ? startCap : endCap;
            var far = nearFirst ? endCap : startCap;
            var a = body.GetVertex(start).Point;
            var b = body.GetVertex(end).Point;
            var nearPoint = nearFirst ? a : b;
            var farPoint = nearFirst ? b : a;
            if (Math.Abs(top.Inward.Dot(wall.Inward)) > AngularRoundoff ||
                !farPoint.OffsetFrom(nearPoint).TryGetLengthAndDirection(out var length, out var away) ||
                !(length > round.Radius + reach) || away.Add(near.Face.Inward).Length > AngularRoundoff ||
                near.Face.Inward.Subtract(far.Face.Inward).Length > AngularRoundoff ||
                Math.Abs(away.Dot(top.Inward)) > AngularRoundoff || Math.Abs(away.Dot(wall.Inward)) > AngularRoundoff ||
                !Along(near.FirstEnd, nearPoint, wall.Inward) || !Along(near.SecondEnd, nearPoint, top.Inward.Scale(-1)) ||
                !Along(far.FirstEnd, farPoint, wall.Inward) || !Along(far.SecondEnd, farPoint, top.Inward) ||
                body.GetFace(near.Face.Id) is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                    DraftedSurface: null, NativeScrewProvenance: null, ScrewSweepDefinition: null, MassAttribute: null })
                return false;

            for (var i = 0; i < body.Edges.Length; i++)
                if (!HasCertifiedTwoOwnerTrims(body, new(i), tolerance, requireSameClock: false, token))
                    return false;
            if (!body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: token).IsOutward ||
                !TryCreateStraightRound(PlaneForOpenRound(top, 1, round.Radius), PlaneForOpenRound(wall, 1, round.Radius),
                    a, b, out var patch, tolerance))
                return false;

            var surface = patch.Surface;
            var clock = surface.ActiveSurfaceBounds.U;
            var label = new CylinderFaceLabel(patch.Cylinder.Frame, patch.Cylinder.Radius);
            if (!TryReadThreeEdgeStairEnd(body, top, wall, startCap, start, surface, clock.Min, nearFirst, reach, tolerance, token, out var firstEnd) ||
                !TryReadThreeEdgeStairEnd(body, top, wall, endCap, end, surface, clock.Max, !nearFirst, reach, tolerance, token, out var lastEnd) ||
                !ClearsOpenRoundFaces(body, top.Id, wall.Id, startCap.Face.Id, endCap.Face.Id, surface, tolerance))
                return false;
            var newWall = new BrepEdgeId(body.Edges.Length);
            var topRail = new OpenRoundRail(top.Id, top.Loop, (id, curve) =>
                id == round.Edge ? ProjectOpenTrim(curve, top) : id == firstEnd.Top.Id ? firstEnd.Top.RailTrim : lastEnd.Top.RailTrim);
            var wallRail = new OpenRoundRail(wall.Id, wall.Loop, (id, curve) =>
                id == newWall ? ProjectOpenTrim(curve, wall) : id == firstEnd.Wall.Id ? firstEnd.Wall.RailTrim : lastEnd.Wall.RailTrim);
            if (!TryAssembleOpenRound(body, round.Edge, start, end, topRail, wallRail, firstEnd.End, lastEnd.End,
                    surface, label, out var staged))
                return false;

            var edges = staged.Edges.ToArray();
            var loops = staged.Loops.ToArray();
            var faces = staged.Faces.ToArray();
            var shells = staged.Shells.ToArray();
            var regions = staged.Regions.ToArray();
            var firstArc = new BrepEdgeId(body.Edges.Length + 1);
            var lastArc = new BrepEdgeId(body.Edges.Length + 2);
            foreach (var id in new[] { firstArc, lastArc })
            {
                var rib = edges[id.Index];
                if (!TryReadOpenCircle(rib, reach, out var circle, out var sweep) ||
                    Math.Abs(circle.Radius - round.Radius) > reach ||
                    Math.Abs(sweep - Math.PI / 2) * round.Radius > reach)
                    return false;
                edges[id.Index] = rib with { CurveLabel = circle };
            }
            foreach (var side in new[] { firstEnd.Top, firstEnd.Wall, lastEnd.Top, lastEnd.Wall })
                if (!side.Extends)
                    KeepClippedClock(body, edges, loops, side);

            var edited = new HashSet<BrepEdgeId>
            {
                round.Edge, newWall, firstArc, lastArc, firstEnd.Top.Id, firstEnd.Wall.Id, lastEnd.Top.Id, lastEnd.Wall.Id,
            };
            var radial = new BrepEdgeUseReference[]?[edges.Length];
            for (var index = 0; index < body.Edges.Length; index++)
            {
                token.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(index);
                if (edited.Contains(id) || body.GetAuthoredRadialUses(index) is not { } previous)
                    continue;
                radial[index] = Array.ConvertAll(previous, use =>
                {
                    var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                    var oldTrim = body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    var slot = Enumerable.Range(0, loop.TrimCount).Single(position =>
                    {
                        var trim = loop.GetTrim(position);
                        return trim.Edge == id && trim.IsReversed == use.IsUpper && ReferenceEquals(trim.ParameterCurve, oldTrim.ParameterCurve);
                    });
                    return use with { TrimIndex = slot };
                });
            }
            var candidate = new Brep(staged.Vertices.ToArray(), edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
                .ReanchorAuthoredRadialUses(token);
            if (!TryCoverTaperedWedgeRoundoff(candidate, [start, end, new(body.Vertices.Length), new(body.Vertices.Length + 1)],
                    reach, out var vertices))
                return false;
            candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: body.Tolerance)
                .ReanchorAuthoredRadialUses(token);
            foreach (var id in edited)
                if (!HasCertifiedTwoOwnerTrims(candidate, id, tolerance, requireSameClock: true, token))
                    return false;
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            token.ThrowIfCancellationRequested();
            result = candidate;
            added = new(body.Faces.Length);
            return true;

            (bool? First, bool? Second) ReadRoles(PlanarTaperCap cap, BrepVertexId vertex) =>
                (body.GetEdgeConvexityAtVertex(cap.FirstEdge, vertex, 1e-6),
                    body.GetEdgeConvexityAtVertex(cap.SecondEdge, vertex, 1e-6));

            bool Along(Point3d point, Point3d origin, Vector3d direction) =>
                point.OffsetFrom(origin).TryGetLengthAndDirection(out var run, out var axis) &&
                run > round.Radius + reach && axis.Subtract(direction).Length <= AngularRoundoff;

            static PlanarTaperCap Swap(PlanarTaperCap a) =>
                new(a.Face, a.SecondEdge, a.FirstEdge, a.SecondEnd, a.FirstEnd);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadThreeEdgeStairEnd(Brep body, PlanarTaperFace top, PlanarTaperFace wall, PlanarTaperCap cap,
        BrepVertexId vertex, BSplineSurface round, double station, bool near, double reach, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out ThreeEdgeStairEnd? end)
    {
        end = null;
        var rib = round.CreateIsoCurveAtU(station);
        var a = rib.ControlPoints[0];
        var b = rib.ControlPoints[^1];
        var face = body.GetFace(cap.Face.Id);
        if (face.Plane is not { } plane ||
            !FitsPlanarEndCut(body, cap.Face, body.GetVertex(vertex).Point, a, b, rib, tolerance,
                near ? BrepFacePointLocation.Outside : BrepFacePointLocation.Interior) ||
            !TryReadThreeEdgeStairSide(body, top.Id, cap.Face.Id, cap.FirstEdge, vertex, a, extends: false,
                reach, token, out var first) ||
            !TryReadThreeEdgeStairSide(body, wall.Id, cap.Face.Id, cap.SecondEdge, vertex, b, extends: near,
                reach, token, out var last))
            return false;

        var onCap = new BSplineCurve(rib.Degree, Array.ConvertAll(rib.ControlPoints.ToArray(), point =>
        {
            var uv = plane.GetParameters(point);
            return new Point3d(uv.X, uv.Y, 0);
        }), rib.Knots, rib.Weights);
        var bounds = face.Surface.ActiveSurfaceBounds;
        foreach (var trim in new[] { onCap, first.CapTrim, last.CapTrim })
            foreach (var control in trim.ControlPoints)
                bounds = bounds.Include(new Point2d(control.X, control.Y));
        BrepFace? extended = null;
        if (near)
        {
            var original = face.Surface.ActiveSurfaceBounds;
            if (bounds == original)
                return false;
            extended = new BrepFace(plane, bounds, face.Loops.ToArray(), face.FirstSideIsReversed).WithTolerance(face.Tolerance);
            var cover = extended.Surface.CoverCoincidentSurface(face.Surface, reach, allowWrappedSeams: false, cancellationToken: token);
            if (cover is not { Status: CoincidentSurfaceCoverStatus.Covered, OtherMap: { } map } ||
                !ReferenceEquals(cover.Surface, extended.Surface) || map != new SurfaceCoverMap(original, original))
                return false;
        }
        var capForm = extended?.Surface ?? face.Surface;
        if (!Lift(rib, onCap, capForm) || !Lift(first.Curve, first.CapTrim, capForm) || !Lift(last.Curve, last.CapTrim, capForm) ||
            !Lift(first.Curve, first.RailTrim, body.GetFace(top.Id).Surface) ||
            !Lift(last.Curve, last.RailTrim, body.GetFace(wall.Id).Surface))
            return false;
        var range = round.ActiveSurfaceBounds.V;
        var onRound = new LineSegment3d(new(station, range.Min, 0), new(station, range.Max, 0))
            .ToBSplineCurve(new(rib.DomainStart, rib.DomainEnd));
        end = new(new(cap.Face.Id, cap.Face.Loop, first.Id, last.Id, rib, onRound, onCap,
            new(first.Curve, first.CapTrim), new(last.Curve, last.CapTrim), extended), first, last);
        return true;

        bool Lift(BSplineCurve curve, BSplineCurve trim, BSplineSurface owner) =>
            CurveGapQueries.TryBoundLiftGapInDomain(curve, trim, owner, owner.ActiveSurfaceBounds,
                new(curve.DomainStart, curve.DomainEnd), tolerance, token, out _);
    }

    private static bool TryReadThreeEdgeStairSide(Brep body, BrepFaceId wall, BrepFaceId cap, BrepEdgeId id, BrepVertexId vertex,
        Point3d point, bool extends, double reach, CancellationToken token, [NotNullWhen(true)] out ThreeEdgeStairSide? side)
    {
        side = null;
        var edge = body.GetEdge(id);
        if (edge is not { StartVertex: { } a, EndVertex: { } b } || a != vertex && b != vertex ||
            extends && edge.MassAttribute is not null ||
            !ReadLine(edge.Curve, out var curve) || !ReadPcurve(wall, out var wallTrim) || !ReadPcurve(cap, out var capTrim))
            return false;
        var from = curve.ControlPoints[0];
        var to = curve.ControlPoints[^1];
        var direction = to.OffsetFrom(from);
        if (!direction.TryGetLengthAndDirection(out var length, out var axis))
            return false;
        var distance = point.OffsetFrom(from).Dot(axis);
        var station = edge.Interval.Evaluate(distance / length);
        if (!CurveGapQueries.TryBoundPointDistance(point, from.Along(axis, distance), out var gap) || gap > reach ||
            (extends ? a == vertex ? !(station < edge.Interval.Min) : !(station > edge.Interval.Max) :
                !(edge.Interval.Min < station && station < edge.Interval.Max)))
            return false;
        var range = a == vertex ? new ParameterInterval(station, edge.Interval.Max) : new ParameterInterval(edge.Interval.Min, station);
        var built = Write(curve);
        var wallBuilt = Write(wallTrim);
        var capBuilt = Write(capTrim);
        if (extends && (!HoldsClock(curve, built) || !HoldsClock(wallTrim, wallBuilt) || !HoldsClock(capTrim, capBuilt)))
            return false;
        side = new(id, built, wallBuilt, capBuilt, extends);
        return true;

        bool ReadLine(ICurve3d source, [NotNullWhen(true)] out BSplineCurve? line)
        {
            line = BrepCurveGeometry.ReadExactAffineSpline(source, edge.Interval);
            return line is { Degree: 1, ControlPoints.Length: 2 } &&
                (line.Weights.IsEmpty || line.Weights is [var weight, var equal] && weight == equal);
        }

        bool ReadPcurve(BrepFaceId owner, [NotNullWhen(true)] out BSplineCurve? trim)
        {
            foreach (var use in body.GetRadialEdgeUses(id))
                if (use.Face == owner)
                    return ReadLine(body.GetLoop(body.GetFace(owner).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve, out trim);
            trim = null;
            return false;
        }

        BSplineCurve Write(BSplineCurve source) => extends ? source.ExtendToParameter(station) : source.Extract(range);
        bool HoldsClock(BSplineCurve source, BSplineCurve edited) =>
            source.TryBoundCorrespondenceGap(edge.Interval, edited, edge.Interval, out var error, cancellationToken: token) && error <= reach;
    }

    private static void KeepClippedClock(Brep body, BrepEdge[] edges, BrepLoop[] loops, ThreeEdgeStairSide side)
    {
        var id = side.Id;
        var source = body.GetEdge(id);
        var target = edges[id.Index];
        if (target.Interval != side.Clock)
            throw new InvalidOperationException("The retained stair leg must keep its original interval.");
        edges[id.Index] = source with { StartVertex = target.StartVertex, EndVertex = target.EndVertex, Interval = target.Interval };
        foreach (var use in body.GetRadialEdgeUses(id))
        {
            var loopId = body.GetFace(use.Face).Loops[use.LoopIndex];
            var original = body.GetLoop(loopId).GetTrim(use.TrimIndex);
            var loop = loops[loopId.Index];
            var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
            var index = Array.FindIndex(trims, trim => trim.Edge == id && trim.IsReversed == original.IsReversed);
            if (index < 0)
                throw new InvalidOperationException("The retained stair leg must keep both original owners.");
            var form = original.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : original.ParameterCurve;
            trims[index] = trims[index] with { ParameterCurve = new BoundedUvCurve(form, target.Interval) };
            loops[loopId.Index] = new(trims);
        }
    }
}
