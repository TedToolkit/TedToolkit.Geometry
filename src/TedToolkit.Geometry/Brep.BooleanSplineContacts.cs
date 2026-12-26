// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts full face coincidence and mate selection from boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep? TryCombineSplineBoundaryContacts(Brep first, Brep second, BrepBooleanOperation operation,
        double tolerance, CancellationToken cancellationToken, BrepBooleanTrace? provenance = null)
    {
        if (!first._edges.Any(edge => edge.Curve is BSplineCurve && !IsAffineBooleanEdge(edge.Curve)) ||
            !second._edges.Any(edge => edge.Curve is BSplineCurve && !IsAffineBooleanEdge(edge.Curve)))
            return null;

        var sidesA = ReadMaterialSides(first);
        var sidesB = ReadMaterialSides(second);
        if (sidesA.Any(side => !side.HasValue) || sidesB.Any(side => !side.HasValue))
            return null;
        if (HaveSameSplineBoundary())
            return operation == BrepBooleanOperation.Difference ? CreateEmptyBody(tolerance) : first;

        if (operation == BrepBooleanOperation.Union &&
            TryPairLoftWalls(first, second, tolerance, cancellationToken, out var left, out var right) &&
            sidesA[left.Index]!.Value.IsReversed == sidesB[right.Index]!.Value.IsReversed &&
            MatchSplineLoops(first, left, second, right, compareCharts: false, tolerance, cancellationToken) is { Count: 4 } rims)
            return AssembleBooleanBoundary(first, second, ExteriorWithout(sidesA, left), ExteriorWithout(sidesB, right),
                rims, tolerance, cancellationToken, planarCuts: [], matchSplineTrimIntervals: true,
                provenance: provenance, guardUnionMaterial: true);

        var capsA = PlanarCaps(first, sidesA).ToArray();
        var capsB = PlanarCaps(second, sidesB).ToArray();
        foreach (var (a, normalA, anchor) in capsA)
            foreach (var (b, normalB, otherAnchor) in capsB)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (normalA.Dot(normalB) >= 0 || normalA.Cross(normalB).Length > 1e-12 ||
                    Math.Abs(otherAnchor.OffsetFrom(anchor).Dot(normalA)) > tolerance)
                    continue;
                var other = second;
                var mates = MatchSplineLoops(first, a.Face, second, b.Face, compareCharts: false, tolerance, cancellationToken);
                IReadOnlyList<PeriodicBandDeparture>? moved = null;
                if (mates is null && AlignPeriodicCapRims(first, a.Face, second, b.Face, tolerance, cancellationToken) is { } alignment)
                {
                    (other, moved) = alignment;
                    mates = MatchSplineLoops(first, a.Face, other, b.Face, compareCharts: false, tolerance, cancellationToken);
                }
                if (mates is null || !IsBoundedByCap(first, a.Face, normalA, anchor) || !IsBoundedByCap(other, b.Face, normalB, anchor))
                    continue;
                return operation switch
                {
                    BrepBooleanOperation.Intersection => CreateEmptyBody(tolerance),
                    BrepBooleanOperation.Difference => first,
                    _ => AssembleBooleanBoundary(first, other, ExteriorWithout(sidesA, a.Face), ExteriorWithout(sidesB, b.Face),
                        mates, tolerance, cancellationToken, matchSplineTrimIntervals: true, mergeContinuousSplineBands: true,
                        movedBands: moved, provenance: provenance, guardUnionMaterial: true),
                };
            }
        return null;

        bool HaveSameSplineBoundary()
        {
            if (first._faces.Length != second._faces.Length || first._vertices.Length != second._vertices.Length ||
                first._edges.Length != second._edges.Length)
                return false;
            var remaining = Enumerable.Range(0, sidesB.Length).ToHashSet();
            for (var i = 0; i < sidesA.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var match = -1;
                foreach (var other in remaining)
                {
                    if (sidesA[i]!.Value.IsReversed != sidesB[other]!.Value.IsReversed ||
                        !MatchSplineSupports(first._faces[i], second._faces[other], tolerance) ||
                        MatchSplineLoops(first, new(i), second, new(other), compareCharts: true, tolerance, cancellationToken) is null)
                        continue;
                    if (match >= 0)
                        return false;
                    match = other;
                }
                if (match < 0)
                    return false;
                remaining.Remove(match);
            }
            return true;
        }

        IEnumerable<(BrepFaceUse Side, Vector3d Normal, Point3d Anchor)> PlanarCaps(Brep body, BrepFaceUse?[] sides)
        {
            foreach (var material in sides)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var side = material!.Value;
                var face = body.GetFace(side.Face);
                if (face.ProceduralSweep is not null || face.ProceduralBlend is not null || face.Loops.IsEmpty ||
                    (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)) is not { } plane ||
                    !plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
                    !u.Cross(v).TryNormalizeDirection(out var normal))
                    continue;
                var boundary = body.GetFaceEdgeIds(side.Face);
                if (boundary.Any(edge => body.GetEdge(edge).Curve is BSplineCurve curve && !IsAffineBooleanEdge(curve)))
                    yield return (side, side.IsReversed ? normal.Scale(-1) : normal, plane.Origin);
            }
        }

        bool IsBoundedByCap(Brep body, BrepFaceId cap, Vector3d normal, Point3d anchor)
        {
            // Positive spline weights put each modeled support on the same side as its control hull.
            // Supports touching the plane must touch only along a rim covered by the cap boundary.
            var capFace = body.GetFace(cap);
            for (var i = 0; i < body._faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (i == cap.Index)
                    continue;
                var face = body._faces[i];
                if (face.ProceduralBlend is not null || face.ProceduralSweep is not null)
                    return false;
                foreach (var weight in face.Surface.Weights)
                    if (!(weight > 0))
                        return false;
                var touches = false;
                foreach (var point in face.Surface.ControlPoints)
                {
                    var height = point.OffsetFrom(anchor).Dot(normal);
                    if (!(height >= -tolerance))
                        return false;
                    touches |= height <= tolerance;
                }
                if (touches && !BrepStitcher.HasMatchedExtremalRim(body, capFace, face))
                    return false;
            }
            return true;
        }

        static BrepFaceUse[] ExteriorWithout(BrepFaceUse?[] sides, BrepFaceId face) => sides.Select(side => side!.Value)
            .Where(side => side.Face != face).Select(side => side with { IsReversed = !side.IsReversed }).ToArray();
    }

    private static bool MatchSplineSupports(BrepFace first, BrepFace second, double tolerance)
    {
        if (first.ProceduralBlend is not null || first.ProceduralSweep is not null || second.ProceduralBlend is not null ||
            second.ProceduralSweep is not null)
            return false;
        var a = first.Surface;
        var b = second.Surface;
        if (a.DegreeU != b.DegreeU || a.DegreeV != b.DegreeV || !a.KnotsU.SequenceEqual(b.KnotsU) ||
            !a.KnotsV.SequenceEqual(b.KnotsV) || !a.Weights.SequenceEqual(b.Weights))
            return false;
        for (var i = 0; i < a.ControlPoints.Length; i++)
            if (!(a.ControlPoints[i].OffsetFrom(b.ControlPoints[i]).Length <= tolerance))
                return false;
        return true;
    }

    private static List<BooleanEdgeMate>? MatchSplineLoops(Brep first, BrepFaceId firstFace, Brep second, BrepFaceId secondFace,
        bool compareCharts, double tolerance, CancellationToken cancellationToken)
    {
        var a = first.GetFace(firstFace).Loops;
        var b = second.GetFace(secondFace).Loops;
        if (a.Length != b.Length || a.IsEmpty)
            return null;
        var mates = new Dictionary<BrepEdgeId, BooleanEdgeMate>();
        var used = new HashSet<int>();
        for (var i = 0; i < a.Length; i++)
        {
            var match = -1;
            List<BooleanEdgeMate>? pairs = null;
            for (var j = i == 0 ? 0 : 1; j < (i == 0 ? 1 : b.Length); j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (used.Contains(j) || MatchLoop(first.GetLoop(a[i]), second.GetLoop(b[j])) is not { } potential)
                    continue;
                if (match >= 0)
                    return null;
                match = j;
                pairs = potential;
            }
            if (pairs is null)
                return null;
            used.Add(match);
            foreach (var mate in pairs)
                if (!mates.TryAdd(mate.First, mate) && mates[mate.First] != mate)
                    return null;
        }
        if (mates.Count != mates.Values.Select(mate => mate.Second).Distinct().Count())
            return null;
        return [.. mates.Values];

        List<BooleanEdgeMate>? MatchLoop(BrepLoop left, BrepLoop right)
        {
            if (left.TrimCount != right.TrimCount || left.TrimCount == 0)
                return null;
            var matched = new List<BooleanEdgeMate>();
            var available = Enumerable.Range(0, right.TrimCount).ToHashSet();
            for (var i = 0; i < left.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = left.GetTrim(i);
                var index = -1;
                BooleanEdgeMate? mate = null;
                foreach (var j in available)
                {
                    var other = right.GetTrim(j);
                    if (!TryMatchTrim(trim, other, out var candidate))
                        continue;
                    if (index >= 0)
                        return null;
                    index = j;
                    mate = candidate;
                }
                if (index < 0)
                    return null;
                available.Remove(index);
                if (mate is { } paired)
                    matched.Add(paired);
            }
            return matched;
        }

        bool TryMatchTrim(BrepTrim aTrim, BrepTrim bTrim, out BooleanEdgeMate? mate)
        {
            mate = null;
            if (aTrim.Edge is not { } firstEdge || bTrim.Edge is not { } secondEdge)
                return compareCharts && aTrim.SingularVertex is { } pa && bTrim.SingularVertex is { } pb &&
                    first.GetVertex(pa).Point.OffsetFrom(second.GetVertex(pb).Point).Length <= tolerance &&
                    MatchParameterCurves(aTrim, bTrim, reversed: false);
            var edge = first.GetEdge(firstEdge);
            var other = second.GetEdge(secondEdge);
            if (edge.StartVertex is not { } a0 || edge.EndVertex is not { } a1 || other.StartVertex is not { } b0 ||
                other.EndVertex is not { } b1 || ReadBooleanSpline(edge.Curve, edge.Interval) is not { } firstSpline ||
                ReadBooleanSpline(other.Curve, other.Interval) is not { } secondSpline)
                return false;
            var forward = Matches(false);
            var reversed = Matches(true);
            if (forward == reversed)
                return false;
            var aligned = reversed ? secondSpline.Reverse() : secondSpline;
            var gap = firstSpline.FitsAlignedCurve(aligned, 0) ? 0 : tolerance;
            mate = new(firstEdge, secondEdge, reversed, gap, HasIndependentParameterization: true);
            return true;

            bool Matches(bool reverse)
            {
                if (!(first.GetVertex(a0).Point.OffsetFrom(second.GetVertex(reverse ? b1 : b0).Point).Length <= tolerance) ||
                    !(first.GetVertex(a1).Point.OffsetFrom(second.GetVertex(reverse ? b0 : b1).Point).Length <= tolerance))
                    return false;
                if (compareCharts && (aTrim.IsReversed != (bTrim.IsReversed ^ reverse) || !MatchParameterCurves(aTrim, bTrim, reverse)))
                    return false;
                return firstSpline.FitsAlignedCurve(reverse ? secondSpline.Reverse() : secondSpline, tolerance);
            }
        }

        bool MatchParameterCurves(BrepTrim aTrim, BrepTrim bTrim, bool reversed)
        {
            var x = aTrim.ParameterCurve;
            var y = bTrim.ParameterCurve;
            return ReadBooleanSpline(x, new(x.DomainStart, x.DomainEnd)) is { } firstSpline &&
                ReadBooleanSpline(y, new(y.DomainStart, y.DomainEnd)) is { } secondSpline &&
                firstSpline.FitsAlignedCurve(reversed ? secondSpline.Reverse() : secondSpline, 1e-12);
        }
    }

    private static BSplineCurve? ReadBooleanSpline(ICurve3d curve, ParameterInterval range) => curve switch
    {
        BoundedUvCurve bounded => ReadBooleanSpline(bounded.Source, range),
        BSplineCurve or BSplineCurve2d or Line3d or LineSegment3d when range.Length > 0 && double.IsFinite(range.Length)
            => BrepCurveGeometry.ToBoundedSpline(curve, range, 0),
        _ => null,
    };
}
