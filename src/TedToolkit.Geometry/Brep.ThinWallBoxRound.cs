// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's WR-707 rectangular hollow section and open fit from band_cuts.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct ThinWallBox(Bounds3d Outer, Bounds3d Inner,
        int GuideAxis, double Side, Point3d GuideStart, Point3d GuideEnd, double CavityStart);

    internal bool TryRoundThinWallBox(BrepEdgeRound round, double proof, CancellationToken token,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace, out double? fitRadius)
    {
        rounded = null;
        roundFace = default;
        fitRadius = null;
        try
        {
            if (ReadThinWallBox(round.Edge, proof, token) is not { } box)
                return false;

            var across = 1 - box.GuideAxis;
            var low = Coordinate(box.Outer.Min, across);
            var high = Coordinate(box.Outer.Max, across);
            var side = box.Side == high ? ((RoundedInterval)high).TightSubtract(Coordinate(box.Inner.Max, across)) :
                ((RoundedInterval)Coordinate(box.Inner.Min, across)).TightSubtract(low);
            var roof = ((RoundedInterval)box.Outer.Max.Z).TightSubtract(box.Inner.Max.Z);
            var r = (RoundedInterval)round.Radius;
            var reach = Math.Min(((RoundedInterval)high).TightSubtract(low).Low,
                ((RoundedInterval)box.Outer.Max.Z).TightSubtract(box.Outer.Min.Z).Low);
            var authoredZone = GetEdge(round.Edge).Tolerance;
            var clearance = ((RoundedInterval)Math.Max(4 * proof, Math.Max(Tolerance, authoredZone))).TightMultiply(2);
            if (!(round.Radius > clearance.High && r.TightAdd(clearance).High < reach) ||
                !(side.Low > clearance.High && roof.Low > clearance.High))
                return false;

            // The cut is confined to the r-by-r corner square. Inside that square its
            // removal increases toward both outer supports, so the hollow corner
            // alone decides the first contact. The larger root follows from
            // (r - side)^2 + (r - roof)^2 = r^2 with r >= max(side, roof).
            var radicand = side.TightMultiply(roof).TightMultiply(2);
            if (!(radicand.IsFinite && radicand.Low > 0))
                return false;
            var contact = side.TightAdd(roof).TightAdd(RoundedInterval.Outward(
                Math.Sqrt(radicand.Low), Math.Sqrt(radicand.High)));
            if (!(contact.IsFinite && contact.Low > 0))
                return false;

            if (r.TightSubtract(clearance).Low > contact.High)
            {
                // Portable constructed boxes carry the default modeling zone on the body.
                // An explicitly stored edge zone takes precedence for the open fit.
                var zone = authoredZone > 0 ? authoredZone : Tolerance;
                var margin = ((RoundedInterval)zone).TightMultiply(1000);
                var retry = contact.TightSubtract(margin).Low;
                if (margin.IsFinite && margin.Low > clearance.High && retry > clearance.High)
                    fitRadius = retry;
                return false;
            }

            if (!(r.TightAdd(clearance).High < contact.Low))
                return false;

            var outerSize = box.Outer.Max.OffsetFrom(box.Outer.Min);
            var outer = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(box.Outer.Min.OffsetFrom(default)),
                outerSize.X, outerSize.Y, outerSize.Z);
            var guides = Enumerable.Range(0, outer.Edges.Length).Select(index => new BrepEdgeId(index))
                .Where(id => SameThinWallGuide(outer.GetEdge(id), box)).ToArray();
            if (guides is not [var guide] ||
                !ExactRoundBuilder.TryRoundSelectedBoxEdges(outer, [new(guide, round.Radius)], out var roundedOuter,
                    out _, proof, token))
                return false;

            var innerSize = box.Inner.Max.OffsetFrom(box.Inner.Min);
            var inner = BrepPrimitives.CreateBox(
                Frame3d.Identity.Translate(new(box.Inner.Min.X, box.Inner.Min.Y, box.CavityStart)),
                innerSize.X, innerSize.Y, box.Inner.Max.Z - box.CavityStart);
            var candidate = Boolean(roundedOuter, inner, BrepBooleanOperation.Difference, Tolerance, token);
            if (HoldThinWallMouth(candidate, box.Inner) is not { } held ||
                !held.HasRetainedThinWallBox(box, out var cylinder, out var planar, round.Radius, proof, token) ||
                !HasSameThinWallCavityEdges(held, box.Inner) ||
                held.RestoreThinWallPlanes(planar) is not { } restored ||
                !restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !restored.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;

            roundFace = cylinder;
            rounded = restored;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private ThinWallBox? ReadThinWallBox(BrepEdgeId guideId, double proof, CancellationToken token)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (11, 24, 16, 12) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || !(Tolerance > 0 && double.IsFinite(Tolerance)) ||
            _vertices.Any(vertex => !vertex.Point.IsFinite || vertex.MassAttribute is not null))
            return null;

        var points = _vertices.Select(vertex => vertex.Point).ToArray();
        var x = points.Select(point => point.X).Distinct().Order().ToArray();
        var y = points.Select(point => point.Y).Distinct().Order().ToArray();
        var z = points.Select(point => point.Z).Distinct().Order().ToArray();
        if (x.Length != 4 || y.Length != 4 || z.Length != 3)
            return null;
        var outer = new Bounds3d(x[0], y[0], z[0], x[3], y[3], z[2]);
        var inner = new Bounds3d(x[1], y[1], z[0], x[2], y[2], z[1]);
        if (!points.ToHashSet().SetEquals(ThinWallCorners(outer).Concat(ThinWallCorners(inner))) ||
            new[] { x[1] - x[0], x[2] - x[1], x[3] - x[2], y[1] - y[0], y[2] - y[1], y[3] - y[2],
                z[1] - z[0], z[2] - z[1] }.Any(width => !(width > 64 * Math.Max(proof, Tolerance))) ||
            GetEdge(guideId) is not { Curve: LineSegment3d guide, StartVertex: not null, EndVertex: not null } ||
            guide.Start.Z != z[2] || guide.End.Z != z[2])
            return null;

        var axis = guide.Start.X != guide.End.X && guide.Start.Y == guide.End.Y ? 0 :
            guide.Start.X == guide.End.X && guide.Start.Y != guide.End.Y ? 1 : -1;
        if (axis < 0 || Math.Min(Coordinate(guide.Start, axis), Coordinate(guide.End, axis)) != Coordinate(outer.Min, axis) ||
            Math.Max(Coordinate(guide.Start, axis), Coordinate(guide.End, axis)) != Coordinate(outer.Max, axis))
            return null;
        var across = 1 - axis;
        var side = Coordinate(guide.Start, across);
        if (side != Coordinate(outer.Min, across) && side != Coordinate(outer.Max, across) ||
            GetRadialEdgeUses(guideId) is not [var a, var b] || a.Face == b.Face)
            return null;

        var mouth = ThinWallCorners(inner).Where(point => point.Z == inner.Min.Z).ToHashSet();
        if (_vertices.Any(vertex => vertex.Tolerance != (mouth.Contains(vertex.Point) ? Tolerance : 0)))
            return null;

        double? cavityStart = null;
        var cavityLines = 0;
        var unit = new ParameterInterval(0, 1);
        for (var index = 0; index < _edges.Length; index++)
        {
            token.ThrowIfCancellationRequested();
            var edge = _edges[index];
            if (edge.MassAttribute is not null || edge.CurveLabel is not null || edge.IsNativeBareLine.HasValue ||
                !IsThinWallBoxLine(edge) || GetRadialEdgeUses(new(index)) is not [_, _] ||
                !TryBoundEdgeTrimGap(new(index), proof, out _, token))
                return null;
            var start = GetVertex(edge.StartVertex!.Value).Point;
            var end = GetVertex(edge.EndVertex!.Value).Point;
            var fromMouth = mouth.Contains(start);
            var toMouth = mouth.Contains(end);
            if (index == guideId.Index ? !(edge.Tolerance >= 0 && double.IsFinite(edge.Tolerance)) :
                edge.Tolerance != (fromMouth && toMouth ? Tolerance : 0))
                return null;

            if (fromMouth != toMouth && start.X == end.X && start.Y == end.Y)
            {
                // The vertical cavity edges keep subintervals of the four original cutter clocks.
                if (edge.Curve is not LineSegment3d line || Math.Max(start.Z, end.Z) != inner.Max.Z ||
                    Math.Max(line.Start.Z, line.End.Z) != inner.Max.Z)
                    return null;
                var bottom = Math.Min(line.Start.Z, line.End.Z);
                if (!(bottom < inner.Min.Z) || cavityStart is { } previous && bottom != previous)
                    return null;
                cavityStart = bottom;
                cavityLines++;
            }
            else if (edge.Interval != unit)
                return null;
        }
        if (cavityLines != 4 || cavityStart is not { } cutterBottom)
            return null;

        var outward = ReadOutwardSides();
        var matched = new HashSet<int>();
        if (!HasThinWallBoxPatch(outer, 2, high: false, inward: false, outward, matched, inner))
            return null;
        for (var component = 0; component < 3; component++)
        foreach (var highSide in new[] { false, true })
        {
            if (component == 2 && !highSide)
                continue;
            if (!HasThinWallBoxPatch(outer, component, highSide, inward: false, outward, matched) ||
                !HasThinWallBoxPatch(inner, component, highSide, inward: true, outward, matched))
                return null;
        }
        return matched.Count == _faces.Length &&
            CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            CheckOutwardSolid(cancellationToken: token).IsOutward
            ? new(outer, inner, axis, side, guide.Start, guide.End, cutterBottom) : null;
    }

    private bool HasRetainedThinWallBox(ThinWallBox box, out BrepFaceId roundFace, out HashSet<int> planar,
        double radius, double proof, CancellationToken token)
    {
        roundFace = default;
        planar = [];
        if ((_faces.Length, _edges.Length, _vertices.Length) != (12, 27, 18) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;

        var outward = ReadOutwardSides();
        var matched = new HashSet<int>();
        if (!HasThinWallBoxPatch(box.Outer, 2, high: false, inward: false, outward, matched, box.Inner))
            return false;
        for (var component = 0; component < 3; component++)
        foreach (var high in new[] { false, true })
        {
            token.ThrowIfCancellationRequested();
            if (component == 2 && !high)
                continue;
            if (!HasThinWallBoxPatch(box.Inner, component, high, inward: true, outward, matched))
                return false;
        }
        var across = 1 - box.GuideAxis;
        if (!HasThinWallBoxPatch(box.Outer, across, box.Side == Coordinate(box.Outer.Min, across), inward: false, outward, matched))
            return false;

        var axis = box.GuideAxis == 0 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        var sides = Enumerable.Range(0, _faces.Length).Where(i => _faces[i].SurfaceLabel is CylinderFaceLabel).ToArray();
        if (sides is not [var cylinder] || _faces[cylinder].SurfaceLabel is not CylinderFaceLabel label ||
            Math.Abs(label.Radius - radius) > proof || label.Frame.ZAxis.Cross(axis).Length > CertifiedGeometry.Gamma(128))
            return false;
        var center = label.Frame.Origin;
        var expectedSide = box.Side == Coordinate(box.Outer.Min, across) ? box.Side + radius : box.Side - radius;
        if (Math.Abs(Coordinate(center, across) - expectedSide) > proof ||
            Math.Abs(center.Z - (box.Outer.Max.Z - radius)) > proof)
            return false;
        planar = matched;
        roundFace = new(cylinder);
        return true;
    }

    private bool HasThinWallBoxPatch(Bounds3d bounds, int axis, bool high, bool inward, bool?[] outward, HashSet<int> matched,
        Bounds3d? opening = null)
    {
        var level = Coordinate(high ? bounds.Max : bounds.Min, axis);
        var direction = (axis, high != inward) switch
        {
            (0, false) => new Vector3d(-1, 0, 0),
            (0, true) => new Vector3d(1, 0, 0),
            (1, false) => new Vector3d(0, -1, 0),
            (1, true) => new Vector3d(0, 1, 0),
            (2, false) => new Vector3d(0, 0, -1),
            _ => new Vector3d(0, 0, 1),
        };
        var outline = ThinWallCorners(bounds).Where(point => Coordinate(point, axis) == level).ToHashSet();
        var hole = opening is { } cavity
            ? ThinWallCorners(cavity).Where(point => Coordinate(point, axis) == level).ToHashSet()
            : null;
        var found = -1;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (outward[i] is not { } reversed ||
                face.MassAttribute is not null || face.Tolerance != 0 || face.SurfaceLabel is not null ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.ScrewSweepDefinition is not null || face.Loops.Length != (hole is null ? 1 : 2) ||
                (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)) is not { } plane ||
                !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) ||
                (reversed ? normal.Scale(-1) : normal) != direction ||
                Coordinate(plane.Origin, axis) != level)
                continue;
            var onPlane = true;
            foreach (var point in face.Surface.ControlPoints)
                onPlane &= Coordinate(point, axis) == level;
            if (!onPlane || !HasThinWallBoxLoop(face.Loops[0], outline) ||
                hole is not null && !HasThinWallBoxLoop(face.Loops[1], hole))
                continue;
            if (found >= 0)
                return false;
            found = i;
        }
        return found >= 0 && matched.Add(found);
    }

    private bool HasThinWallBoxLoop(BrepLoopId id, HashSet<Point3d> expected)
    {
        var loop = GetLoop(id);
        if (loop.TrimCount != 4 || loop.Vertex is not null)
            return false;
        var points = new HashSet<Point3d>();
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } edgeId)
                return false;
            var edge = GetEdge(edgeId);
            if (!IsThinWallBoxLine(edge) || !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not
                    { Degree: 1, ControlPoints.Length: 2 } uv ||
                !HasThinWallAffineWeights(uv) ||
                (trim.IsReversed ? edge.EndVertex : edge.StartVertex) is not { } vertex ||
                !points.Add(GetVertex(vertex).Point))
                return false;
        }
        return points.SetEquals(expected);
    }

    private bool IsThinWallBoxLine(BrepEdge edge)
    {
        if (edge.StartVertex is not { } first || edge.EndVertex is not { } last ||
            !(edge.Interval.Min >= edge.Curve.DomainStart && edge.Interval.Max <= edge.Curve.DomainEnd &&
              edge.Interval.Min < edge.Interval.Max))
            return false;
        var start = GetVertex(first).Point;
        var end = GetVertex(last).Point;
        if (((start.X != end.X ? 1 : 0) + (start.Y != end.Y ? 1 : 0) + (start.Z != end.Z ? 1 : 0)) != 1)
            return false;
        if (edge.Curve is LineSegment3d)
            return edge.Curve.Evaluate(edge.Interval.Min) == start &&
                edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left) == end;
        return IsExactNormalBoxLine(edge.Curve, start, end) && edge.Interval == new ParameterInterval(0, 1);
    }

    private static bool HasThinWallAffineWeights(BSplineCurve curve) =>
        curve.Weights.IsEmpty || curve.Weights is [var first, var last] && first > 0 && first == last;

    private Brep? HoldThinWallMouth(Brep candidate, Bounds3d inner)
    {
        var vertices = (BrepVertex[])candidate._vertices.Clone();
        var matched = new HashSet<int>();
        foreach (var point in ThinWallCorners(inner).Where(point => point.Z == inner.Min.Z))
        {
            var original = _vertices.Single(vertex => vertex.Point == point);
            var room = CertifiedGeometry.Gamma(128) * point.MaximumMagnitude;
            var found = -1;
            for (var i = 0; i < vertices.Length; i++)
            {
                var vertex = vertices[i];
                if (vertex.Tolerance != original.Tolerance ||
                    (new RoundedVector3d(vertex.Point) - new RoundedVector3d(point)).ScaledLength().High > room)
                    continue;
                if (found >= 0)
                    return null;
                found = i;
            }
            if (found < 0 || !matched.Add(found))
                return null;

            var incident = 0;
            foreach (var edge in candidate._edges)
            {
                var atStart = edge.StartVertex?.Index == found;
                if (!atStart && edge.EndVertex?.Index != found)
                    continue;
                // The three retained affine carriers all name the exact original portal point.
                if (edge.Curve is not LineSegment3d ||
                    (atStart ? edge.Curve.Evaluate(edge.Interval.Min) :
                        edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)) != point)
                    return null;
                incident++;
            }
            if (incident != 3)
                return null;
            vertices[found] = original;
        }
        return new(vertices, candidate._edges, candidate._loops, candidate._faces, candidate._shells, candidate._regions,
            candidate._authoredRadialUses, tolerance: candidate.Tolerance);
    }

    private bool HasSameThinWallCavityEdges(Brep candidate, Bounds3d inner)
    {
        var original = Read(this);
        var retained = Read(candidate);
        return original.Count == 12 && retained.Count == original.Count &&
            original.All(pair => retained.TryGetValue(pair.Key, out var edge) && edge == pair.Value);

        Dictionary<(Point3d Start, Point3d End), (LineSegment3d Carrier, ParameterInterval Clock, double Zone)> Read(Brep body)
        {
            var edges = new Dictionary<(Point3d, Point3d), (LineSegment3d, ParameterInterval, double)>();
            foreach (var edge in body._edges)
            {
                if (edge.StartVertex is not { } first || edge.EndVertex is not { } last)
                    continue;
                var start = body.GetVertex(first).Point;
                var end = body.GetVertex(last).Point;
                if (!inner.Contains(start) || !inner.Contains(end))
                    continue;
                if (edge.Curve is not LineSegment3d line || !edges.TryAdd((start, end), (line, edge.Interval, edge.Tolerance)))
                    return [];
            }
            return edges;
        }
    }

    private Brep? RestoreThinWallPlanes(HashSet<int> planar)
    {
        var faces = (BrepFace[])_faces.Clone();
        foreach (var index in planar)
        {
            var source = faces[index];
            if (source.Plane is not null)
                continue;
            if (SurfaceParameterCurves.TryReadAffinePatch(source.Surface, relativeTolerance: 0) is not { } plane)
                return null;
            var replacement = new BrepFace(plane, source.Surface.ActiveSurfaceBounds, source.Loops.ToArray(),
                source.FirstSideIsReversed, source.MassAttribute).WithTolerance(source.Tolerance);
            if (!SameSplineChart(source.Surface, replacement.Surface))
                return null;
            faces[index] = replacement;
        }
        return new(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    private static IEnumerable<Point3d> ThinWallCorners(Bounds3d box)
    {
        for (var i = 0; i < 8; i++)
            yield return new((i & 1) == 0 ? box.Min.X : box.Max.X,
                (i & 2) == 0 ? box.Min.Y : box.Max.Y, (i & 4) == 0 ? box.Min.Z : box.Max.Z);
    }

    private static bool SameThinWallGuide(BrepEdge edge, ThinWallBox box) =>
        edge.Curve is LineSegment3d line &&
        (line.Start == box.GuideStart && line.End == box.GuideEnd || line.Start == box.GuideEnd && line.End == box.GuideStart);
}
