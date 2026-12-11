// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Prepares the bounded short-arc crossing from solidcore-ops/tests/blend.rs (#17511).

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record ShortArcRoundArm(BrepEdgeId Guide, BrepFaceId Wall, BrepEdgeId Upright, BrepEdgeId Bottom,
        BrepVertexId OriginalCorner, StraightRoundPatch? Straight);

    internal sealed record ShortArcRoundCrossing(BrepFaceId Cap, BrepFaceId Floor, Frame3d TopFrame,
        double GuideRadius, double Radius, double DiagonalRun, double DiagonalFall, double BottomDepth, double GuideHeight,
        ShortArcRoundArm[] Arms, CircularRoundPatch Arc, double SourceDebit)
    {
        // The parameter follows the meridian from the wall rail to the top rail. Both roots
        // are on the continued line, but only the first root stays on the original arc.
        internal (Point3d OnArc, Point3d PastArc) EvaluateCrossings(double meridian)
        {
            if (!(0 <= meridian && meridian <= Math.PI / 2))
                throw new ArgumentOutOfRangeException(nameof(meridian));
            var (sin, cos) = PlanarConic.SinCos(meridian);
            var setback = Radius * (1 - cos);
            var diagonal = double.Hypot(DiagonalRun, DiagonalFall);
            var anchor = GuideRadius * DiagonalRun / diagonal;
            var normal = setback - anchor;
            var tangent = Math.Sqrt((GuideRadius - anchor) * (GuideRadius + anchor - 2 * setback));
            var z = Radius * (sin - 1);
            return (Point(-tangent), Point(tangent));

            Point3d Point(double station) => TopFrame.ToWorld(new Point3d(
                (normal * DiagonalFall - station * DiagonalRun) / diagonal,
                (-normal * DiagonalRun - station * DiagonalFall) / diagonal, z));
        }
    }

    internal static bool TryPrepareShortArcRoundCrossing(Brep body, ReadOnlySpan<BrepEdgeRound> selection, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out ShortArcRoundCrossing? prepared)
    {
        prepared = null;
        token.ThrowIfCancellationRequested();
        if (selection.Length != 5 || body.Faces.Length != 7 || body.Loops.Length != 7 || body.Edges.Length != 15 ||
            body.Vertices.Length != 10 || body.Regions.Length != 2 || !body.IsManifoldSolid ||
            !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;

        var radius = selection[0].Radius;
        if (!(radius > 32 * tolerance && double.IsFinite(radius)))
            return false;
        var picked = new HashSet<BrepEdgeId>();
        foreach (var guide in selection)
        {
            if (guide.Edge.Index < 0 || guide.Edge.Index >= body.Edges.Length || guide.Radius != radius || !picked.Add(guide.Edge))
                return false;
        }

        try
        {
            return TryPrepareShortArcRoundCrossingCore(body, selection[0].Edge, picked, radius, tolerance, token, out prepared);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryPrepareShortArcRoundCrossingCore(Brep body, BrepEdgeId first, HashSet<BrepEdgeId> picked,
        double radius, double tolerance, CancellationToken token, [NotNullWhen(true)] out ShortArcRoundCrossing? prepared)
    {
        prepared = null;
        var perimeter = body.GetRadialEdgeUses(first).ToArray().Select(use => use.Face).Distinct()
            .Where(face => body.GetFace(face).Loops is [var loop] && body.GetLoop(loop).TrimCount == picked.Count &&
                picked.SetEquals(body.GetLoop(loop).Edges.ToArray().Select(use => use.Edge))).ToArray();
        var exterior = body.Regions.ToArray().SingleOrDefault(region => region.IsExterior);
        if (perimeter is not [var cap] || exterior is null || exterior.Shells is not [var outside] ||
            body.GetShell(outside).Faces.Length != body.Faces.Length || !TryReadPlane(cap, out var capPlane))
            return false;

        // A complete stock proof keeps the actual parameter curves on all fifteen edges,
        // including both clocks of the curved wall and the untouched bottom.
        for (var i = 0; i < body.Edges.Length; i++)
        {
            if (!HasCertifiedTwoOwnerTrims(body, new(i), tolerance, requireSameClock: false, token))
                return false;
        }

        var loopUses = body.GetLoop(body.GetFace(cap).Loops[0]).Edges.ToArray();
        var circular = loopUses.Where(use => !IsStraight(use.Edge)).ToArray();
        if (circular is not [var curved] || !TryReadOpenCircle(body.GetEdge(curved.Edge), tolerance / 8, out var recognized, out var angle) ||
            body.GetRadialEdgeUses(curved.Edge).ToArray().Select(use => use.Face).Where(id => id != cap).ToArray() is not [var curvedWall])
            return false;

        var wall = body.GetFace(curvedWall);
        if (!PlainFace(wall) || wall.SurfaceLabel is not (null or CylinderFaceLabel))
            return false;
        var cylinder = wall.SurfaceLabel is CylinderFaceLabel label ? new CylinderSurface3d(label.Frame, label.Radius) :
            new CylinderSurface3d(recognized.Frame, recognized.Radius);
        if (!wall.Surface.LiesOnAnalyticSupport(cylinder))
            return false;

        var scale = Math.Max(1, Math.Max(cylinder.Frame.Origin.OffsetFrom(default).Length,
            body.Vertices.ToArray().Max(vertex => vertex.Point.OffsetFrom(default).Length)));
        var debit = Math.Min(tolerance / 32, CertifiedGeometry.Gamma(96) * scale);
        var angular = CertifiedGeometry.Gamma(96);
        var axis = capPlane.Normal;
        var guideRadius = cylinder.Radius;
        if (axis.Cross(cylinder.Frame.ZAxis).Length > angular || Math.Abs(guideRadius - recognized.Radius) > debit ||
            Math.Abs(angle - Math.PI / 2) > angular || !(radius > guideRadius * angle / 2 + debit))
            return false;
        var center = cylinder.Frame.Origin.Along(axis, capPlane.Origin.OffsetFrom(cylinder.Frame.Origin).Dot(axis));
        var authored = body.GetEdge(curved.Edge);
        var circleClock = authored.Interval.Midpoint;
        var radial = authored.Curve.Evaluate(circleClock).OffsetFrom(center);
        if (center.OffsetFrom(recognized.Center).Length > debit || !TryReadTop(curved, out var a, out var b) ||
            !radial.TryNormalizeDirection(out var normal) || !TryReadOutside(curvedWall, out var wallSide) ||
            body.GetRadialEdgeUses(curved.Edge).ToArray().Where(use => use.Face == curvedWall).ToArray() is not [var wallTrim] ||
            !body.TryGetEdgeUseFaceFrame(wallTrim, circleClock, wallSide, out var frameAtArc) ||
            frameAtArc.Normal.Direction.Dot(normal) <= .5 + frameAtArc.Normal.ErrorBound)
            return false;
        foreach (var edge in body.Edges)
        {
            if (edge.StartVertex is not { } sourceStart || edge.EndVertex is not { } sourceEnd ||
                edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right).OffsetFrom(body.GetVertex(sourceStart).Point).Length > debit ||
                edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).OffsetFrom(body.GetVertex(sourceEnd).Point).Length > debit)
                return false;
        }
        var radialA = body.GetVertex(a).Point.OffsetFrom(center);
        var radialB = body.GetVertex(b).Point.OffsetFrom(center);
        if (radialA.Cross(radialB).Dot(axis) < 0)
        {
            Array.Reverse(loopUses);
            for (var i = 0; i < loopUses.Length; i++)
                loopUses[i] = loopUses[i] with { IsReversed = !loopUses[i].IsReversed };
            (radialA, radialB) = (radialB, radialA);
        }
        var start = Array.FindIndex(loopUses, use => use.Edge == curved.Edge);
        var ordered = Enumerable.Range(0, loopUses.Length).Select(i => loopUses[(i + start) % loopUses.Length]).ToArray();
        if (!Frame3d.TryCreateFromStep(center, axis, radialA, out var frame) ||
            radialA.Subtract(frame.XAxis.Scale(guideRadius)).Length > debit ||
            radialB.Subtract(frame.YAxis.Scale(guideRadius)).Length > debit)
            return false;

        var top = new BrepVertexId[5];
        var wallIds = new BrepFaceId[5];
        for (var i = 0; i < ordered.Length; i++)
        {
            if (!TryReadTop(ordered[i], out top[i], out var to) || !TryReadTop(ordered[(i + 1) % 5], out var next, out _) || to != next ||
                body.GetRadialEdgeUses(ordered[i].Edge).ToArray().Select(use => use.Face).Where(id => id != cap).ToArray() is not [var owner])
                return false;
            wallIds[i] = owner;
        }
        if (top.Distinct().Count() != 5 || wallIds.Distinct().Count() != 5 ||
            Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Where(id => id != cap && !wallIds.Contains(id)).ToArray()
                is not [var floor] || !TryReadPlane(floor, out var lowerPlane) || lowerPlane.Normal.Add(axis).Length > angular)
            return false;
        var height = center.OffsetFrom(lowerPlane.Origin).Dot(axis);
        if (!(height > radius + 8 * debit))
            return false;
        var positions = top.Select(id => body.GetVertex(id).Point).ToArray();
        var local = positions.Select(frame.ToLocal).ToArray();
        var run = -local[2].X;
        var fall = guideRadius - local[2].Y;
        var depth = -local[3].Y;
        if (local.Any(point => Math.Abs(point.Z) > debit) || Math.Abs(local[3].X + run) > debit ||
            Math.Abs(local[4].X - guideRadius) > debit || Math.Abs(local[4].Y + depth) > debit ||
            !ProvesShortArcRoundProfile(guideRadius, radius, run, fall, depth, debit))
            return false;

        // The circle's intrinsic clock can run either way. The cylinder has the
        // same point set after reversing its axis, but the circular round follows
        // that axis when it sweeps into the cap's original outward quarter.
        if (cylinder.Frame.ZAxis.Dot(axis) < 0)
        {
            if (!Frame3d.TryCreateFromStep(cylinder.Frame.Origin, cylinder.Frame.ZAxis.Scale(-1), cylinder.Frame.XAxis,
                    out var directed))
                return false;
            cylinder = new(directed, guideRadius);
            if (!wall.Surface.LiesOnAnalyticSupport(cylinder))
                return false;
        }
        if (!TryCreateCircularRound(new(capPlane, -radius), new(cylinder, -radius), positions[0], Math.PI / 2,
                out var arc, tolerance) || Math.Abs(arc.Centerline.Circle.Radius - (guideRadius - radius)) > debit ||
            ((ICurve3d)arc.FirstRail).Evaluate(arc.FirstRail.EndAngleRadians)
                .OffsetFrom(center.Along(frame.YAxis, guideRadius - radius)).Length > debit)
            return false;

        var low = new BrepVertexId[5];
        var upright = new BrepEdgeId[5];
        for (var i = 0; i < top.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var point = top[i];
            var candidates = Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
                .Where(id => !picked.Contains(id) && (body.GetEdge(id).StartVertex == point || body.GetEdge(id).EndVertex == point)).ToArray();
            if (candidates is not [var id] || !TryOtherVertex(id, point, out low[i]) || !IsStraight(id) ||
                body.GetVertex(low[i]).Point.OffsetFrom(positions[i].Along(axis, -height)).Length > debit)
                return false;
            upright[i] = id;
        }
        if (low.Distinct().Count() != 5)
            return false;

        var arms = new ShortArcRoundArm[5];
        for (var i = 0; i < arms.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var next = (i + 1) % arms.Length;
            var owner = wallIds[i];
            var guide = ordered[i].Edge;
            var bottom = body.GetFaceEdgeIds(owner).Where(id => TryOtherVertex(id, low[i], out var end) && end == low[next]).ToArray();
            if (bottom is not [var lower] || !new HashSet<BrepEdgeId>(body.GetFaceEdgeIds(owner))
                    .SetEquals([guide, upright[i], upright[next], lower]) ||
                !body.GetFaceEdgeIds(floor).Contains(lower) ||
                !TryPrepareArm(i, owner, lower, positions[i], positions[next], out var straight))
                return false;
            arms[i] = new(guide, owner, upright[i], lower, top[i], straight);
        }

        prepared = new(cap, floor, frame, guideRadius, radius, run, fall, depth, height, arms, arc, debit);
        return true;

        bool TryReadPlane(BrepFaceId face, [NotNullWhen(true)] out PlanarSurface3d? plane)
        {
            plane = null;
            var source = body.GetFace(face);
            if (!PlainFace(source) || source.SurfaceLabel is not null || source.Loops.Length != 1 ||
                !AffineSurfaceChart.TryCreate(source.Surface, out _) ||
                (source.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(source.Surface, relativeTolerance: 0)) is not { } actual ||
                !TryReadOutside(face, out var outward))
                return false;
            plane = outward.IsReversed ? actual.SwapParameterAxes() : actual;
            return true;
        }

        bool TryReadOutside(BrepFaceId id, out BrepFaceUse use)
        {
            use = default;
            if (body.GetShell(outside).Faces.ToArray().Where(side => side.Face == id).ToArray() is not [var found])
                return false;
            use = found;
            return true;
        }

        bool TryReadTop(BrepEdgeUse use, out BrepVertexId from, out BrepVertexId to)
        {
            from = to = default;
            var edge = body.GetEdge(use.Edge);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b)
                return false;
            (from, to) = use.IsReversed ? (b, a) : (a, b);
            return true;
        }

        bool TryOtherVertex(BrepEdgeId edge, BrepVertexId at, out BrepVertexId other)
        {
            var use = body.GetEdge(edge);
            var found = use.StartVertex == at ? use.EndVertex : use.EndVertex == at ? use.StartVertex : null;
            other = found.GetValueOrDefault();
            return found.HasValue && other != at;
        }

        bool IsStraight(BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            return BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is
                { Degree: 1, Weights.IsEmpty: true, ControlPoints.Length: 2 };
        }

        bool TryPrepareArm(int index, BrepFaceId owner, BrepEdgeId bottom, Point3d from, Point3d to, out StraightRoundPatch? patch)
        {
            patch = null;
            if (index == 0)
                return TryReadOpenCircle(body.GetEdge(bottom), tolerance / 8, out var lowerCircle, out var sweep) &&
                    Math.Abs(sweep - angle) <= angular && Math.Abs(lowerCircle.Radius - guideRadius) <= debit &&
                    lowerCircle.Center.OffsetFrom(center.Along(axis, -height)).Length <= debit;
            return IsStraight(bottom) && TryReadPlane(owner, out var plane) &&
                to.OffsetFrom(from).Cross(axis).TryNormalizeDirection(out var expected) &&
                expected.Subtract(plane.Normal).Length <= angular &&
                Math.Abs(from.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= debit &&
                Math.Abs(to.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= debit &&
                TryCreateStraightRound(new(capPlane, -radius), new(plane, -radius), from, to, out patch, tolerance);
        }

        static bool PlainFace(BrepFace face) => face.ProceduralBlend is null && face.ProceduralSweep is null &&
            face.ScrewSweepDefinition is null && face.DraftedSurface is null && face.NativeScrewProvenance is null;
    }

    private static bool ProvesShortArcRoundProfile(double guide, double r, double run, double fall, double depth, double debit)
    {
        if (!(0 < fall && fall < guide && r + 8 * debit < guide && r + 8 * debit < run && r + 8 * debit < depth))
            return false;
        var slope = ((Interval)fall).TightDivide(run);
        var length = new Interval(Math.BitDecrement(double.Hypot(run, fall)), Math.BitIncrement(double.Hypot(run, fall)));
        var scale = length.TightDivide(run);
        var anchor = ((Interval)guide).TightDivide(scale);
        var rootSquare = ((Interval)guide).TightSubtract(anchor)
            .TightMultiply(((Interval)guide).TightAdd(anchor).TightSubtract(((Interval)r).TightMultiply(2)));
        // The near root stays in the quarter sector: comparison of the two positive
        // square roots reduces to q * (scale - 1) > 0 for every 0 < q <= r.
        // The other root has negative local X since q < anchor. The linear joint at
        // the left wall and both right-angle joints have their least room at q = r.
        var leftRoom = ((Interval)guide).TightSubtract(fall).TightAdd(depth)
            .TightSubtract(scale.TightAdd(1).TightSubtract(slope).TightMultiply(r));
        return scale.Low > 1 && anchor.Low > r + 8 * debit && rootSquare.Low > 64 * debit * debit &&
            leftRoom.Low > 8 * debit && ((Interval)guide).TightAdd(run).TightSubtract(((Interval)r).TightMultiply(2)).Low > 8 * debit;
    }
}
