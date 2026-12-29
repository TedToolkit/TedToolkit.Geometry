// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the neutral rim arc in solidcore-ops/src/offset/tests.rs and the circular blend in blend/fillet_exact.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record DraftedCylinderArcSide(BrepEdgeId Rim, BrepFaceId Wall, BrepVertexId Corner, BrepEdgeId Ellipse);

    internal sealed record DraftedCylinderArcFit(BrepFaceId Cap, BrepFaceId Flat, BrepEdgeId Chord, BrepEdgeId Seam,
        BrepVertexId SeamVertex, DraftedCylinderArcSide First, DraftedCylinderArcSide Last, SurfaceSplineForm Form,
        TorusPlaneIntersectionCurve FirstRib, TorusPlaneIntersectionCurve LastRib);

    internal static bool TryPrepareDraftedCylinderArcFit(Brep stock, BrepEdgeId selected, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out DraftedCylinderArcFit? fit)
    {
        fit = null;
        token.ThrowIfCancellationRequested();
        if (!(radius > tolerance && double.IsFinite(radius)) || stock.Faces.Length is < 4 or > 5 ||
            stock.Shells.Length != 2 || !stock.IsManifoldSolid || stock.GetMaterialCensus() != (1, 0) ||
            (uint)selected.Index >= stock.Edges.Length || stock.GetRadialEdgeUses(selected) is not [var a, var b] || a.Face == b.Face)
            return false;

        var cylinder = a.Face;
        var cap = b.Face;
        if (stock.GetFace(cylinder).SurfaceLabel is not CylinderFaceLabel)
            (cylinder, cap) = (cap, cylinder);
        if (stock.GetFace(cylinder).SurfaceLabel is not CylinderFaceLabel label ||
            stock.GetFace(cap) is not { Loops.Length: 1, DraftedSurface: null, ProceduralBlend: null } capFace ||
            !AffineSurfaceChart.TryCreate(capFace.Surface, out var capChart))
            return false;

        var edges = stock.GetFaceEdgeIds(cap, outerLoopOnly: true);
        if (edges.Length != 3)
            return false;
        var material = stock.Shells[stock.GetRegion(stock.Shells[0].Region).IsVoid ? 1 : 0];
        if (material.Faces.Length != stock.Faces.Length || !material.WireEdges.IsEmpty)
            return false;
        var capUse = material.Faces.ToArray().Single(use => use.Face == cap);
        var axis = capChart.Frame.ZAxis.Scale(capUse.IsReversed ? 1 : -1);
        if (axis.Cross(label.Frame.ZAxis).Length * label.Radius > tolerance / 8)
            return false;
        var center = label.Frame.Origin.Along(axis, capChart.Frame.Origin.OffsetFrom(label.Frame.Origin).Dot(axis));
        if (!Frame3d.TryCreateFromStep(center, axis, label.Frame.XAxis, out var ringFrame))
            return false;
        var ring = new Circle3d(ringFrame, label.Radius);
        if (!ReadRim(selected, out _, out var selectedStart, out var selectedEnd))
            return false;

        var chords = edges.Where(id => id != selected && stock.GetRadialEdgeUses(id).ToArray().Any(use =>
            use.Face != cap && stock.GetFace(use.Face).DraftedSurface is { OriginalSupport: PlanarSurface3d, Support: PlanarSurface3d })).ToArray();
        if (chords is not [var chord] || stock.GetEdge(chord) is not { StartVertex: { } start, EndVertex: { } end } guide ||
            start == end || guide.MassAttribute is not null || stock.GetVertex(start).MassAttribute is not null ||
            stock.GetVertex(end).MassAttribute is not null ||
            !FollowsBoxSegment(guide, stock.GetVertex(start).Point, stock.GetVertex(end).Point, tolerance))
            return false;
        var mate = edges.Single(id => id != chord && id != selected);
        if (!ReadRim(mate, out var mateWall, out var mateStart, out var mateEnd))
            return false;

        var joins = new[] { selectedStart, selectedEnd }.Intersect(new[] { mateStart, mateEnd }).ToArray();
        if (joins is not [var join] || join == start || join == end || stock.GetVertex(join).MassAttribute is not null)
            return false;
        var selectedCorner = selectedStart == join ? selectedEnd : selectedStart;
        var mateCorner = mateStart == join ? mateEnd : mateStart;
        if (selectedCorner != start && selectedCorner != end || mateCorner != (selectedCorner == start ? end : start) ||
            stock.GetEdgeConvexityAtVertex(selected, selectedCorner, AngularRoundoff) is not true ||
            stock.GetEdgeConvexityAtVertex(mate, mateCorner, AngularRoundoff) is not true)
            return false;

        var seam = Enumerable.Range(0, stock.Edges.Length).Select(index => new BrepEdgeId(index)).Where(id =>
            id != selected && id != mate && (stock.GetEdge(id).StartVertex == join || stock.GetEdge(id).EndVertex == join)).ToArray();
        if (seam is not [var seamId] || stock.GetEdge(seamId) is not { StartVertex: { } seamStart, EndVertex: { } seamEnd, MassAttribute: null } seamEdge ||
            stock.GetRadialEdgeUses(seamId) is not [var seamA, var seamB] || seamA.IsUpper == seamB.IsUpper ||
            !((seamA.Face == cylinder && seamB.Face == mateWall) || (seamA.Face == mateWall && seamB.Face == cylinder)) ||
            !FollowsBoxSegment(seamEdge, stock.GetVertex(seamStart).Point, stock.GetVertex(seamEnd).Point, tolerance) ||
            !DepartsDownward(seamStart == join ? seamEnd : seamStart, join) || !TangentAtJoin(selected, mate, join))
            return false;

        var chordUses = stock.GetRadialEdgeUses(chord);
        if (chordUses is not [var chordA, var chordB] || chordA.Face != cap && chordB.Face != cap)
            return false;
        var flat = chordA.Face == cap ? chordB.Face : chordA.Face;
        var flatFace = stock.GetFace(flat);
        if (flatFace.DraftedSurface is not { OriginalSupport: PlanarSurface3d, Support: PlanarSurface3d support } ||
            !AffineSurfaceChart.TryCreate(flatFace.Surface, out var flatChart) ||
            !TryReadDraftedCylinderChord(stock, flat, cap, cylinder, mateWall, start, end, tolerance, out var neutral) || neutral != cap ||
            !TryReadOpenCap(stock, cap, cylinder, selected, selectedCorner, out var selectedEndSite) ||
            !TryReadOpenCap(stock, cap, mateWall, mate, mateCorner, out var mateEndSite) ||
            selectedEndSite.Id != flat || mateEndSite.Id != flat || selectedEndSite.First != chord || mateEndSite.First != chord)
            return false;

        var flatUse = material.Faces.ToArray().Single(use => use.Face == flat);
        var outward = flatChart.Frame.ZAxis.Scale(flatUse.IsReversed ? 1 : -1);
        var plane = OpenBlendPlane(flatChart);
        if (plane.Normal.Cross(support.Normal).Length > AngularRoundoff ||
            Math.Abs(plane.Origin.OffsetFrom(support.Origin).Dot(support.Normal)) > tolerance / 8)
            return false;
        var transverse = outward.Subtract(axis.Scale(outward.Dot(axis)));
        if (!transverse.TryGetLengthAndDirection(out var transverseLength, out var up) || !up.Cross(axis).TryNormalizeDirection(out var right))
            return false;

        var major = label.Radius - radius;
        var depth = -center.OffsetFrom(plane.Origin).Dot(outward) / transverseLength;
        if (!(depth > tolerance && depth < major - tolerance && outward.Dot(axis) > AngularRoundoff))
            return false;
        var first = new DraftedCylinderArcSide(selected, cylinder, selectedCorner, selectedEndSite.Second);
        var last = new DraftedCylinderArcSide(mate, mateWall, mateCorner, mateEndSite.Second);
        if (stock.GetVertex(first.Corner).Point.OffsetFrom(center).Dot(right) > 0)
            (first, last) = (last, first);
        if (!(stock.GetVertex(first.Corner).Point.OffsetFrom(center).Dot(right) < -tolerance &&
            stock.GetVertex(last.Corner).Point.OffsetFrom(center).Dot(right) > tolerance &&
            stock.GetVertex(join).Point.OffsetFrom(plane.Origin).Dot(outward) < -tolerance))
            return false;

        var torusCenter = center.Along(axis, -radius);
        var turn = double.Lerp(Math.Asin(depth / major), Math.PI / 2, .5);
        var cos = Math.Cos(Math.PI - turn);
        var sin = Math.Sin(Math.PI - turn);
        if (!Frame3d.TryCreateFromStep(torusCenter, axis, right.Scale(cos).Add(up.Scale(sin)), out var frame))
            return false;
        var torus = new TorusFaceLabel(frame, major, radius, 0);
        var angles = new Bounds2d(0, 0, Math.PI + 2 * turn, Math.PI / 2);
        var window = new Bounds2d(flatChart.U, flatChart.V);
        var cut = SurfaceIntersections.CutDPrismTorusBottom(torus, angles, plane, window, tolerance, token);
        if (cut is null || cut.Curves is not [var firstRib, var lastRib] || !cut.Points.IsEmpty ||
            !cut.Torus.Spline.LiesOnAnalyticSupport(new ToroidalSurface3d(frame, major, radius)))
            return false;
        if (firstRib.Curve.ControlPoints[0].OffsetFrom(center).Dot(right) > 0)
            (firstRib, lastRib) = (lastRib, firstRib);
        if (!Fits(firstRib, first, -1, cut.Torus.ModeledDomain.V) || !Fits(lastRib, last, 1, cut.Torus.ModeledDomain.V))
            return false;
        fit = new(cap, flat, chord, seamId, join, first, last, cut.Torus, firstRib, lastRib);
        return true;

        bool ReadRim(BrepEdgeId id, out BrepFaceId wall, out BrepVertexId begin, out BrepVertexId finish)
        {
            wall = default;
            begin = finish = default;
            if (stock.GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face ||
                first.Face != cap && second.Face != cap ||
                stock.GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end, MassAttribute: null } edge || start == end ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve ||
                ConicSectionForm.FromSpline(ring, curve) is not { Angles.Length: > 0 and < Math.Tau })
                return false;
            wall = first.Face == cap ? second.Face : first.Face;
            var face = stock.GetFace(wall);
            if (face is not { SurfaceLabel: CylinderFaceLabel check, Loops.Length: 1, ProceduralBlend: null, DraftedSurface: null } ||
                Math.Abs(check.Radius - ring.Radius) > tolerance / 8 ||
                check.Frame.ZAxis.Cross(axis).Length * ring.Radius > tolerance / 8 ||
                check.Frame.Origin.OffsetFrom(center).Cross(axis).Length > tolerance / 8 ||
                !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(check.Frame, check.Radius)))
                return false;
            begin = start;
            finish = end;
            return true;
        }

        bool DepartsDownward(BrepVertexId lower, BrepVertexId top)
        {
            var delta = stock.GetVertex(lower).Point.OffsetFrom(stock.GetVertex(top).Point);
            return delta.Dot(axis) < -tolerance && delta.Cross(axis).Length <= tolerance / 8;
        }

        bool TangentAtJoin(BrepEdgeId left, BrepEdgeId right, BrepVertexId at)
        {
            var p = Tangent(left);
            var q = Tangent(right);
            return p.TryNormalizeDirection(out var first) && q.TryNormalizeDirection(out var last) &&
                first.Dot(last) < 0 && first.Cross(last).Length <= AngularRoundoff;

            Vector3d Tangent(BrepEdgeId id)
            {
                var edge = stock.GetEdge(id);
                return edge.StartVertex == at ? edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right).FirstDerivative :
                    edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left).FirstDerivative.Scale(-1);
            }
        }

        bool Fits(TorusPlaneIntersectionCurve rib, DraftedCylinderArcSide side, int sign, ParameterInterval tube)
        {
            var clock = new ParameterInterval(rib.Curve.DomainStart, rib.Curve.DomainEnd);
            var trace = rib.PlaneParameters;
            var torusTrace = rib.TorusParameters;
            var uv = torusTrace.ControlPoints;
            var capFirst = uv[0].Y == tube.Max;
            if (rib.IsTangent || rib.PlaneLiftDeviationBound > tolerance || rib.TorusLiftDeviationBound > tolerance ||
                !(capFirst ? uv[^1].Y == tube.Min : uv[0].Y == tube.Min && uv[^1].Y == tube.Max) ||
                !clock.HasSameBounds(trace.DomainStart, trace.DomainEnd) ||
                !clock.HasSameBounds(torusTrace.DomainStart, torusTrace.DomainEnd) || rib.Curve.Weights.IsEmpty)
                return false;
            var origin = new RoundedVector3d(center);
            var lateral = new RoundedVector3d(right);
            for (var i = 0; i < rib.Curve.ControlPoints.Length; i++)
                if (!(rib.Curve.Weights[i] > 0 &&
                    (new RoundedVector3d(rib.Curve.ControlPoints[i]) - origin).Dot(lateral).TightMultiply(sign).Low > tolerance))
                    return false;
            var region = new FaceUvRegion(stock, flatFace, trimRecoveryTolerance: tolerance);
            var intervals = region.ClipInteriorParameterIntervals(trace, token);
            if (intervals is not [var interior] || !interior.IsContainedBy(clock) || !(interior.Length > 0))
                return false;

            // The whole interior run must be connected. Any remainder must be at the
            // corresponding end contact, on the chord or this corner's inclined ellipse.
            return CoversEnd(capFirst ? chord : side.Ellipse, clock.Min, interior.Min, SplineKnotSide.Right) &&
                CoversEnd(capFirst ? side.Ellipse : chord, clock.Max, interior.Max, SplineKnotSide.Left);

            bool CoversEnd(BrepEdgeId id, double endpoint, double inside, SplineKnotSide knotSide)
            {
                var edge = stock.GetEdge(id);
                var contact = rib.Curve.Evaluate(endpoint, knotSide);
                return stock.ClosestPointOnEdge(id, contact, tolerance / 8) is { Distance: var distance } &&
                    distance <= tolerance / 8 &&
                    (endpoint == inside || CurveProximity.TryProveWithinDistance(rib.Curve, new(endpoint, inside),
                        edge.Curve, edge.Interval, tolerance / 2, cancellationToken: token));
            }
        }
    }
}
