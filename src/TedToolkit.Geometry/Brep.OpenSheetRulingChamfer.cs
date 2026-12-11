// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the open tube and held lamina boundary of solidcore-ops/tests/blend.rs (core #3429).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct SheetChamferClip(int Slot, BrepEdgeId Edge, BrepVertexId Retired, double Station);

    private sealed record SheetChamferWall(BrepEdgeUseReference Guide, BrepLoopId Loop, LineSegment3d RailUv,
        SheetChamferClip Start, SheetChamferClip End);

    private readonly record struct OpenSheetRulingStock(BrepVertexId Start, BrepVertexId Stop, Vector3d Axis, double Height,
        BrepEdgeUseReference UseA, BrepEdgeUseReference UseB, OpenSheetSide SideA, OpenSheetSide SideB);

    internal bool TryChamferOpenSheetRuling(BrepEdgeId guide, double setback, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId added) =>
        TryInsertOpenSheetRuling(guide, setback, chamfer: true, tolerance, token, out result, out added);

    internal bool TryRoundOpenSheetRuling(BrepEdgeId guide, double radius, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId added) =>
        TryInsertOpenSheetRuling(guide, radius, chamfer: false, tolerance, token, out result, out added);

    private bool TryInsertOpenSheetRuling(BrepEdgeId guide, double setback, bool chamfer, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId added)
    {
        result = null;
        added = default;
        token.ThrowIfCancellationRequested();
        try
        {
            if (!TryReadOpenSheetRulingStock(guide, out var stock))
                return false;
            var (start, stop, axis, height, useA, useB, sideA, sideB) = stock;
            var p = GetVertex(start).Point;
            var q = GetVertex(stop).Point;

            var clearance = 2 * Math.Max(Tolerance, tolerance);
            var scale = Math.Max(Math.Max(p.MaximumMagnitude, q.MaximumMagnitude),
                Math.Max(GetVertex(sideA.OuterEnd).Point.MaximumMagnitude, GetVertex(sideB.OuterEnd).Point.MaximumMagnitude));
            var reach = Math.BitIncrement(CertifiedGeometry.Gamma(128) * scale);
            if (!(setback > clearance && ((RoundedInterval)setback).TightAdd(clearance).High < Math.Min(sideA.Width, sideB.Width) &&
                  height > clearance && reach > 0 && reach <= tolerance / 16) ||
                !TryReadSheetChamferWall(guide, useA, sideA, start, stop, setback, tolerance, token, out var first) ||
                !TryReadSheetChamferWall(guide, useB, sideB, start, stop, setback, tolerance, token, out var second))
                return false;
            if (!HasOnlyCornerEdges(start, guide, first.Start.Edge, second.Start.Edge) ||
                !HasOnlyCornerEdges(stop, guide, first.End.Edge, second.End.Edge) ||
                !TryReadSheetChamferShell(useA.Face, useB.Face, out var shellIndex, out var sideFirst, out var sideSecond, out var authoredMate) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !ClearsOpenSheetChamfer(p, axis, sideA.Away, sideB.Away, height, setback, useA.Face, useB.Face, tolerance, token))
                return false;

            var firstSense = first.Guide.IsUpper ^ sideFirst.IsReversed;
            var secondSense = second.Guide.IsUpper ^ sideSecond.IsReversed;
            if (firstSense == secondSense)
                return false;
            var candidate = AssembleOpenSheetRuling(guide, start, stop, shellIndex, first, second, firstSense, authoredMate,
                p.Along(sideA.Away, setback), q.Along(sideA.Away, setback), p.Along(sideB.Away, setback), q.Along(sideB.Away, setback),
                chamfer, setback, reach, tolerance, token);
            if (candidate is null)
                return false;
            result = candidate;
            added = new(_faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    internal BrepOpenChamferRefusal.RailLeavesFace? ReadOpenSheetChamferWidthRefusal(BrepEdgeId guide, double setback,
        double tolerance, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        try
        {
            if (!TryReadOpenSheetRulingStock(guide, out var stock))
                return null;
            var (start, stop, _, height, useA, useB, sideA, sideB) = stock;
            var widthA = sideA.Width <= sideB.Width;
            var (use, support) = widthA ? (useA, sideA) : (useB, sideB);
            var width = support.Width;
            var clearance = 2 * Math.Max(Tolerance, tolerance);
            if (!(setback > width && height > clearance && width / 4 > clearance) ||
                !TryReadSheetChamferWall(guide, useA, sideA, start, stop, width / 4, tolerance, token, out var first,
                    requireExactContacts: true) ||
                !TryReadSheetChamferWall(guide, useB, sideB, start, stop, width / 4, tolerance, token, out var second,
                    requireExactContacts: true) ||
                !HasOnlyCornerEdges(start, guide, first.Start.Edge, second.Start.Edge) ||
                !HasOnlyCornerEdges(stop, guide, first.End.Edge, second.End.Edge) ||
                !TryReadSheetChamferShell(useA.Face, useB.Face, out _, out var ownerA, out var ownerB, out _) ||
                (useA.IsUpper ^ ownerA.IsReversed) == (useB.IsUpper ^ ownerB.IsReversed) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return null;

            // Leave a positive band on the limiting support. Another shell can
            // restrict the retry further, so publish a distance only after building it.
            var margin = Math.Max(1000 * GetEdge(guide).Tolerance, 4 * clearance);
            var retry = Math.BitDecrement(width - margin);
            if (Fits(retry))
                return new(guide, use.Face, support.Outer, width, retry);
            retry = Math.BitDecrement(width * .5 - margin);
            return new(guide, use.Face, support.Outer, width, Fits(retry) ? retry : null);

            bool Fits(double distance) => distance > clearance &&
                TryChamferOpenSheetRuling(guide, distance, tolerance, token, out _, out _);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private bool TryReadOpenSheetRulingStock(BrepEdgeId guide, out OpenSheetRulingStock stock)
    {
        stock = default;
        if (_regions is not [{ IsExterior: true }] || _shells.Length == 0 || !(Tolerance > 0 && double.IsFinite(Tolerance)) ||
            _shells.Any(shell => !shell.WireEdges.IsEmpty || shell.Vertex is not null))
            return false;
        var oldGuide = GetEdge(guide);
        var uses = GetRadialEdgeUses(guide);
        if (oldGuide is not { MassAttribute: null, CurveLabel: null } || uses is not [var useA, var useB] || useA.Face == useB.Face ||
            !ReadOpenSheetLine(oldGuide, out var start, out var stop) ||
            GetVertex(start).MassAttribute is not null || GetVertex(stop).MassAttribute is not null)
            return false;
        var p = GetVertex(start).Point;
        var q = GetVertex(stop).Point;
        if (!TryReadCardinalSheetAxis(p, q, out var axis, out var height) ||
            !TryReadOpenSheetSide(useA.Face, guide, start, stop, axis, height, out var sideA, allowAttachedOuter: true) ||
            !TryReadOpenSheetSide(useB.Face, guide, start, stop, axis, height, out var sideB, allowAttachedOuter: true) ||
            sideA.Away.Dot(sideB.Away) != 0 || sideA.Outer == sideB.Outer)
            return false;
        stock = new(start, stop, axis, height, useA, useB, sideA, sideB);
        return true;
    }

    private bool TryReadSheetChamferWall(BrepEdgeId guide, BrepEdgeUseReference guideUse, OpenSheetSide wall,
        BrepVertexId start, BrepVertexId stop, double setback, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out SheetChamferWall? result, bool requireExactContacts = false)
    {
        result = null;
        var face = GetFace(guideUse.Face);
        var loopId = face.Loops[0];
        var loop = GetLoop(loopId);
        var span = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
        if (guideUse.LoopIndex != 0 || loop.GetTrim(guideUse.TrimIndex) is not { Edge: { } guideInTrim } guideTrim ||
            guideInTrim != guide || guideTrim.IsReversed != guideUse.IsUpper || !ReadUv(guideTrim, guide, out var guideUv))
            return false;
        var widthFraction = setback / wall.Width;
        var outerUv = default(LineSegment3d);
        var hasOuter = false;
        SheetChamferClip? near = null;
        SheetChamferClip? far = null;
        for (var slot = 0; slot < loop.TrimCount; slot++)
        {
            token.ThrowIfCancellationRequested();
            if (slot == guideUse.TrimIndex)
                continue;
            var trim = loop.GetTrim(slot);
            if (trim.Edge is not { } id || !ReadUv(trim, id, out var uv))
                return false;
            var edge = GetEdge(id);
            if (id == wall.Outer)
            {
                hasOuter = true;
                outerUv = uv;
                continue;
            }
            var owners = GetRadialEdgeUses(id);
            if (edge.CurveLabel is not null || owners is not [var only] || only.Face != guideUse.Face || only.TrimIndex != slot ||
                only.LoopIndex != 0 || only.IsUpper != trim.IsReversed)
                return false;
            if (edge.StartVertex == start || edge.EndVertex == start)
                near = new(slot, id, start, edge.StartVertex == start ? widthFraction : 1 - widthFraction);
            else if (edge.StartVertex == stop || edge.EndVertex == stop)
                far = new(slot, id, stop, edge.StartVertex == stop ? widthFraction : 1 - widthFraction);
            else
                return false;
        }
        if (!hasOuter || near is not { } first || far is not { } last)
            return false;

        var ra = guideUv.Start.Along(outerUv.Start.OffsetFrom(guideUv.Start), widthFraction);
        var rb = guideUv.End.Along(outerUv.End.OffsetFrom(guideUv.End), widthFraction);
        if (!span.Contains(new Point2d(ra.X, ra.Y)) || !span.Contains(new Point2d(rb.X, rb.Y)))
            return false;
        result = new(guideUse, loopId, new(ra, rb), first, last);
        return true;

        bool ReadUv(BrepTrim trim, BrepEdgeId id, out LineSegment3d uv)
        {
            uv = default;
            var edge = GetEdge(id);
            var active = edge.Interval;
            if (trim.ParameterCurve is not { } parameters || !active.HasSameBounds(parameters.DomainStart, parameters.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(parameters, active) is not { Degree: 1, ControlPoints: [var a, var b], Weights.IsEmpty: true } ||
                a.Z != 0 || b.Z != 0 || !span.Contains(new Point2d(a.X, a.Y)) || !span.Contains(new Point2d(b.X, b.Y)) ||
                !TryBoundEdgeTrimGap(id, tolerance, out _, token))
                return false;
            if (requireExactContacts && (!Binds(active.Min, SplineKnotSide.Right, a) || !Binds(active.Max, SplineKnotSide.Left, b)))
                return false;
            uv = new(a, b);
            return true;

            bool Binds(double clock, SplineKnotSide side, Point3d expected)
            {
                if (parameters.Evaluate(clock, side) != expected)
                    return false;
                var u = expected.X == span.Min.X ? 0 : expected.X == span.Max.X ? 1 : -1;
                var v = expected.Y == span.Min.Y ? 0 : expected.Y == span.Max.Y ? 1 : -1;
                return u >= 0 && v >= 0 && face.Surface.ControlPoints[2 * u + v] == edge.Curve.Evaluate(clock, side);
            }
        }
    }

    private bool HasOnlyCornerEdges(BrepVertexId vertex, BrepEdgeId guide, BrepEdgeId first, BrepEdgeId second)
    {
        if (first == second)
            return false;
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = _edges[i];
            if ((edge.StartVertex == vertex || edge.EndVertex == vertex) && id != guide && id != first && id != second)
                return false;
        }
        return true;
    }

    private bool TryReadSheetChamferShell(BrepFaceId a, BrepFaceId b, out int index, out BrepFaceUse first, out BrepFaceUse second,
        out bool authoredMate)
    {
        index = -1;
        first = second = default;
        authoredMate = false;
        for (var i = 0; i < _shells.Length; i++)
        {
            var shell = _shells[i];
            var aUses = shell.AuthoredFaces.ToArray().Where(use => use.Face == a).ToArray();
            var bUses = shell.AuthoredFaces.ToArray().Where(use => use.Face == b).ToArray();
            if (aUses.Length == 0 && bUses.Length == 0)
                continue;
            if (index >= 0 || aUses.Length is not (1 or 2) || bUses.Length != aUses.Length ||
                aUses.Length == 2 && (aUses[0].IsReversed == aUses[1].IsReversed || bUses[0].IsReversed == bUses[1].IsReversed))
                return false;
            index = i;
            first = aUses[0];
            second = bUses[0];
            authoredMate = aUses.Length == 2;
        }
        return index >= 0;
    }

    private bool ClearsOpenSheetChamfer(Point3d origin, Vector3d axis, Vector3d first, Vector3d second, double height, double setback,
        BrepFaceId a, BrepFaceId b, double tolerance, CancellationToken token)
    {
        var along = new RoundedVector3d(axis);
        var u = new RoundedVector3d(first);
        var v = new RoundedVector3d(second);
        var diagonal = u + v;
        var center = new RoundedVector3d(origin);
        for (var i = 0; i < _faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (id == a || id == b)
                continue;
            var face = GetFace(id);
            var support = new BrepFaceSurface3d(face);
            if (!support.TryGetCertifiedPieceBounds(support.Domain, out var bounds))
                return false;
            var box = new RoundedVector3d(new(bounds.Min.X, bounds.Max.X), new(bounds.Min.Y, bounds.Max.Y), new(bounds.Min.Z, bounds.Max.Z));
            var delta = box - center;
            var margin = ((RoundedInterval)Math.Max(Math.Max(Tolerance, tolerance), face.Tolerance)).TightMultiply(2).High;
            if (Separate(delta.Dot(along), height, margin) || Separate(delta.Dot(u), setback, margin) ||
                Separate(delta.Dot(v), setback, margin) ||
                delta.Dot(diagonal).Low > ((RoundedInterval)setback).TightAdd(((RoundedInterval)margin).TightMultiply(2)).High)
                continue;
            return false;
        }
        return true;

        static bool Separate(RoundedInterval range, double maximum, double margin) => range.IsFinite &&
            (range.High < -margin || range.Low > ((RoundedInterval)maximum).TightAdd(margin).High);
    }

    private Brep? AssembleOpenSheetRuling(BrepEdgeId guide, BrepVertexId start, BrepVertexId stop, int shellIndex,
        SheetChamferWall first, SheetChamferWall second, bool reverse, bool authoredMate, Point3d a0, Point3d a1, Point3d b0, Point3d b1,
        bool chamfer, double setback, double reach, double tolerance, CancellationToken token)
    {
        var patchLoop = new BrepLoopId(_loops.Length);
        ICurve3d nearSection = new LineSegment3d(a0, b0);
        ICurve3d farSection = new LineSegment3d(a1, b1);
        BrepFace patch;
        if (chamfer)
        {
            var plane = PlanarSurface3d.FromPoints(a0, b0, a1);
            patch = new(plane, new(0, 0, 1, 1), [patchLoop], reverse);
        }
        else
        {
            var corner = GetVertex(start).Point;
            var displacement = GetVertex(stop).Point.OffsetFrom(corner);
            var towardFirst = corner.OffsetFrom(a0);
            var towardSecond = corner.OffsetFrom(b0);
            var center = a0.Along(towardSecond.Scale(-1), 1);
            if (!Frame3d.TryCreateOrthonormal(center, towardSecond, towardFirst, out var frame))
                return null;

            // The exact quarter's middle control is the original corner. Positive weights
            // keep the entire extrusion in the same triangle used for the foreign-face check.
            var profile = new BSplineCurve(2, [a0, corner, b0], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
            var surface = BSplineSurface.CreateExtrusion(profile, displacement, SurfaceParameterAxis.V);
            var end = surface.CreateIsoCurveAtV(1);
            if (end.ControlPoints is not [var startFoot, _, var endFoot] || startFoot != a1 || endFoot != b1 ||
                !surface.LiesOnAnalyticSupport(new CylinderSurface3d(frame, setback)))
                return null;
            nearSection = profile;
            farSection = end;
            patch = new(surface, [patchLoop], reverse, modeledDomain: surface.ActiveSurfaceBounds,
                surfaceLabel: new CylinderFaceLabel(frame, setback));
        }

        var vertices = _vertices.ToList();
        vertices[start.Index] = vertices[start.Index] with { Point = a0 };
        vertices[stop.Index] = vertices[stop.Index] with { Point = a1 };
        var rightStart = new BrepVertexId(vertices.Count);
        var rightEnd = new BrepVertexId(vertices.Count + 1);
        vertices.Add(new(b0));
        vertices.Add(new(b1));

        var edges = _edges.ToList();
        edges[guide.Index] = Line(a0, a1, start, stop);
        var rightRail = AppendEdge(new LineSegment3d(b0, b1), rightStart, rightEnd);
        var near = AppendEdge(nearSection, start, rightStart);
        var far = AppendEdge(farSection, stop, rightEnd);
        var loops = _loops.ToList();
        if (!Rewrite(first, guide, start, stop) || !Rewrite(second, rightRail, rightStart, rightEnd))
            return null;

        loops.Add(new([
            new BrepTrim(near, null, false, new LineSegment3d(new(0, 0, 0), new(1, 0, 0))),
            new BrepTrim(rightRail, null, false, new LineSegment3d(new(1, 0, 0), new(1, 1, 0))),
            new BrepTrim(far, null, true, new LineSegment3d(new(0, 1, 0), new(1, 1, 0))),
            new BrepTrim(guide, null, true, new LineSegment3d(new(0, 0, 0), new(0, 1, 0))),
        ]));
        var faces = _faces.ToList();
        var patchFace = new BrepFaceId(faces.Count);
        faces.Add(patch);

        var shells = _shells.ToArray();
        var shell = shells[shellIndex];
        var faceUses = shell.Faces.ToArray().ToList();
        var authored = shell.AuthoredFaces.Length;
        faceUses.Insert(authored, new(patchFace, reverse));
        if (authoredMate)
            faceUses.Insert(authored + 1, new(patchFace, !reverse));
        else if (shell.Faces.Length != authored)
            faceUses.Add(new(patchFace, !reverse));
        shells[shellIndex] = new(shell.Region, faceUses.ToArray(), shell.WireEdges.ToArray(), shell.Vertex, authored + (authoredMate ? 2 : 1));

        var radial = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < _edges.Length; i++)
            if (i != guide.Index)
                radial[i] = GetAuthoredRadialUses(i);
        var edgeArray = edges.ToArray();
        var loopArray = loops.ToArray();
        var faceArray = faces.ToArray();
        var candidate = new Brep(vertices.ToArray(), edgeArray, loopArray, faceArray, shells, _regions, radial, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(token);
        // Retain the literal clip clocks. Their evaluated corner can differ from the analytic foot by arithmetic roundoff.
        if (!ExactRoundBuilder.TryCoverTaperedWedgeRoundoff(candidate, [start, stop, rightStart, rightEnd], reach, out var covered))
            return null;
        candidate = new Brep(covered, edgeArray, loopArray, faceArray, shells, _regions, radial, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(token);

        return CheckEdit(guide, 2) && CheckEdit(rightRail, 2) && CheckEdit(near, 1) && CheckEdit(far, 1) &&
            CheckEdit(first.Start.Edge, 1) && CheckEdit(first.End.Edge, 1) && CheckEdit(second.Start.Edge, 1) && CheckEdit(second.End.Edge, 1) &&
            candidate.GetMaterialCensus() == (0, 0) && candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid
            ? candidate : null;

        BrepEdgeId AppendEdge(ICurve3d curve, BrepVertexId from, BrepVertexId to)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(new(curve, new(0, 1), from, to));
            return id;
        }

        static BrepEdge Line(Point3d a, Point3d b, BrepVertexId from, BrepVertexId to) =>
            new(new LineSegment3d(a, b), new(0, 1), from, to);

        bool Rewrite(SheetChamferWall wall, BrepEdgeId rail, BrepVertexId from, BrepVertexId to)
        {
            var old = GetLoop(wall.Loop);
            var trims = Enumerable.Range(0, old.TrimCount).Select(old.GetTrim).ToArray();
            trims[wall.Guide.TrimIndex] = trims[wall.Guide.TrimIndex] with { Edge = rail, ParameterCurve = wall.RailUv };
            if (!Clip(wall.Start, from) || !Clip(wall.End, to))
                return false;
            loops[wall.Loop.Index] = new(trims);
            return true;

            bool Clip(SheetChamferClip clip, BrepVertexId hold)
            {
                var source = GetEdge(clip.Edge);
                if (!source.Interval.Contains(clip.Station) || clip.Station == source.Interval.Min || clip.Station == source.Interval.Max ||
                    !CurveGapQueries.TryBoundPointDistance(source.Curve.Evaluate(clip.Station), vertices[hold.Index].Point, out var gap) || gap > reach)
                    return false;
                var edited = source.StartVertex == clip.Retired
                    ? source with { StartVertex = hold, Interval = new(clip.Station, source.Interval.Max) }
                    : source with { EndVertex = hold, Interval = new(source.Interval.Min, clip.Station) };
                edges[clip.Edge.Index] = edited.WithNativeCarrier(source.IsNativeBareLine, source.NativeLineBasis);
                var trim = trims[clip.Slot];
                var carrier = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
                trims[clip.Slot] = trim with { ParameterCurve = new BoundedUvCurve(carrier, edited.Interval) };
                return true;
            }
        }

        bool CheckEdit(BrepEdgeId id, int owners)
        {
            token.ThrowIfCancellationRequested();
            var edited = candidate.GetEdge(id);
            var uses = candidate.GetRadialEdgeUses(id);
            if (uses.Length != owners || owners == 2 && uses[0].Face == uses[1].Face ||
                !candidate.TryBoundEdgeTrimGap(id, tolerance, out _, token))
                return false;
            foreach (var use in uses)
            {
                var owner = candidate.GetFace(use.Face);
                var trim = candidate.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
                if (trim.Edge != id || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } parameters ||
                    !edited.Interval.HasSameBounds(parameters.DomainStart, parameters.DomainEnd) ||
                    BrepCurveGeometry.ReadExactAffineSpline(parameters, edited.Interval) is not { } form)
                    return false;
                foreach (var uv in form.ControlPoints)
                    if (!domain.Contains(new Point2d(uv.X, uv.Y)))
                        return false;
            }
            return true;
        }
    }
}
