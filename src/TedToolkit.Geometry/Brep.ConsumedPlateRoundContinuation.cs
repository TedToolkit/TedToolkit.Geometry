// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the earlier-pass support join in blend/fillet_executive/session/overflow_first.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record PlateRoundContinuation(BrepFaceId Cap, BrepFaceId FirstRound, BrepFaceId SecondRound,
        BrepFaceId FarWall, BrepEdgeId Guide, BrepEdgeId EndArc, BrepEdgeId Floor, BrepEdgeId Joint,
        BrepEdgeId FirstRail, BrepEdgeId FarRail, BrepVertexId NearTop, BrepVertexId NearBottom,
        BrepVertexId FarTop, BrepVertexId FarBottom);

    private sealed record PlateRoundMitre(BSplineCurve Curve, BSplineCurve OnFirst, BSplineCurve OnSecond);

    internal bool TryContinueConsumedPlateRound(BrepEdgeRound selection, BrepFaceId earlier, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId roundFace)
    {
        result = null;
        roundFace = default;
        token.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) ||
            this is not { Faces.Length: 8, Edges.Length: 21, Vertices.Length: 14, Loops.Length: 11 } ||
            (uint)earlier.Index >= (uint)_faces.Length || (uint)selection.Edge.Index >= (uint)_edges.Length ||
            GetFace(earlier).SurfaceLabel is not CylinderFaceLabel earlierLabel || earlierLabel.Radius != selection.Radius)
            return false;

        try
        {
            if (ReadPlateRoundContinuation(selection.Edge, earlier) is not { } site ||
                !AffineSurfaceChart.TryCreate(GetFace(site.SecondRound).Surface, out var wallChart) ||
                !TryPlateRoundFrame(GetFace(earlier), tolerance, out var firstAxis, out var firstLength, out var firstReversed))
                return false;

            var radius = selection.Radius;
            var nearBottom = GetVertex(site.NearBottom).Point;
            var farBottom = GetVertex(site.FarBottom).Point;
            var nearTop = GetVertex(site.NearTop).Point;
            var farTop = GetVertex(site.FarTop).Point;
            var across = farBottom.OffsetFrom(nearBottom);
            var up = firstAxis.YAxis;
            var along = firstAxis.XAxis.Scale(-1);
            var inward = DirectionInto(site.FirstRail, site.NearTop);
            var width = across.Dot(along);
            var reach = 8 * tolerance;
            if (!(width > radius + Math.Max(32 * tolerance, 8 * Tolerance)) ||
                across.Subtract(along.Scale(width)).Length > tolerance ||
                farTop.OffsetFrom(farBottom.Along(up, radius)).Length > tolerance ||
                nearTop.OffsetFrom(nearBottom.Along(along, radius).Along(up, radius)).Length > tolerance ||
                !TryUnitRail(site.FirstRail, site.NearTop, firstAxis.ZAxis, radius, reach, inward) ||
                !TryUnitRail(site.FarRail, site.FarTop, firstAxis.ZAxis, radius, reach, inward))
                return false;

            var newNear = nearTop.Along(inward, radius);
            var newFar = farTop.Along(inward, radius);
            var direction = across.Cross(up.Scale(-1)).Dot(wallChart.Frame.ZAxis);
            if (Math.Abs(Math.Abs(direction) - width) > tolerance)
                return false;
            var bottomStart = direction > 0 ? nearBottom : farBottom;
            var extrusion = direction > 0 ? across : across.Scale(-1);
            var topStart = bottomStart.Along(up, radius).Along(inward, radius);
            var profile = BSplineCurve.FromControlNet(2, [topStart, bottomStart.Along(up, radius), bottomStart],
                [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
            var surface = BSplineSurface.CreateExtrusion(profile, extrusion);
            if (!Frame3d.TryCreate(bottomStart.Along(inward, radius), up, inward.Scale(-1), out var labelFrame) ||
                !surface.LiesOnAnalyticSupport(new CylinderSurface3d(labelFrame, radius)))
                return false;

            var oldWall = GetFace(site.SecondRound);
            var replacement = new BrepFace(surface, oldWall.Loops.ToArray(), oldWall.FirstSideIsReversed,
                modeledDomain: surface.ActiveSurfaceBounds, surfaceLabel: new CylinderFaceLabel(labelFrame, radius))
                .WithTolerance(oldWall.Tolerance);
            if (!TryPlateRoundFrame(replacement, tolerance, out var secondAxis, out var secondLength, out var secondReversed) ||
                !BoresClearSecondRound(earlier, secondAxis, radius, reach) ||
                !TryReadPlateRoundMitre(site, replacement, firstAxis, firstLength, firstReversed, secondAxis, secondLength,
                    secondReversed, radius, nearBottom, newNear, reach, token, out var mitre) ||
                !AssemblePlateRoundContinuation(site, replacement, mitre, newNear, newFar, bottomStart, extrusion,
                    tolerance, token, out result))
                return false;
            roundFace = site.SecondRound;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            result = null;
            return false;
        }
    }

    private PlateRoundContinuation? ReadPlateRoundContinuation(BrepEdgeId selected, BrepFaceId earlier)
    {
        if (GetRadialEdgeUses(selected) is not [var a, var b] || a.Face == b.Face ||
            GetEdge(selected) is not { StartVertex: { } topA, EndVertex: { } topB, CurveLabel: null, MassAttribute: null } ||
            topA == topB)
            return null;
        var cap = GetFace(a.Face).Loops.Length == 2 ? a.Face : b.Face;
        var wall = cap == a.Face ? b.Face : a.Face;
        if (GetFace(cap) is not { Loops.Length: 2, SurfaceLabel: null } ||
            GetFace(wall) is not { Loops: [var wallLoop], SurfaceLabel: null, MassAttribute: null } ||
            GetLoop(wallLoop).Edges.Length != 4 ||
            GetFaceEdgeIds(wall).Intersect(GetFaceEdgeIds(earlier)).ToArray() is not [var joint])
            return null;

        var nearTop = HasVertex(joint, topA) ? topA : topB;
        var farTop = nearTop == topA ? topB : topA;
        if (HasVertex(joint, farTop) || OtherVertex(joint, nearTop) is not { } nearBottom ||
            GetFaceEdgeIds(wall).Where(id => id != selected && HasVertex(id, farTop)).ToArray() is not [var endArc] ||
            OtherVertex(endArc, farTop) is not { } farBottom ||
            GetFaceEdgeIds(wall).Where(id => HasVertex(id, nearBottom) && HasVertex(id, farBottom)).ToArray() is not [var floor] ||
            GetFaceEdgeIds(cap).Intersect(GetFaceEdgeIds(earlier)).Where(id => HasVertex(id, nearTop)).ToArray() is not [var firstRail] ||
            GetRadialEdgeUses(endArc) is not [var sideA, var sideB] || sideA.Face == sideB.Face ||
            sideA.Face != wall && sideB.Face != wall)
            return null;

        var farWall = sideA.Face == wall ? sideB.Face : sideA.Face;
        if (GetFace(farWall).SurfaceLabel is not null || GetFaceEdgeIds(cap).Intersect(GetFaceEdgeIds(farWall))
                .Where(id => HasVertex(id, farTop)).ToArray() is not [var farRail] ||
            new[] { joint, endArc, firstRail, farRail }.Any(id => GetEdge(id).MassAttribute is not null) ||
            GetVertex(nearTop).MassAttribute is not null || GetVertex(farTop).MassAttribute is not null)
            return null;
        return new(cap, earlier, wall, farWall, selected, endArc, floor, joint, firstRail, farRail, nearTop, nearBottom, farTop, farBottom);
    }

    private bool HasVertex(BrepEdgeId edge, BrepVertexId id) => GetEdge(edge).StartVertex == id || GetEdge(edge).EndVertex == id;

    private BrepVertexId? OtherVertex(BrepEdgeId id, BrepVertexId vertex)
    {
        var edge = GetEdge(id);
        return edge.StartVertex == vertex ? edge.EndVertex : edge.EndVertex == vertex ? edge.StartVertex : null;
    }

    private Vector3d DirectionInto(BrepEdgeId edge, BrepVertexId from) => OtherVertex(edge, from) is { } other &&
        GetVertex(other).Point.OffsetFrom(GetVertex(from).Point).TryNormalizeDirection(out var direction) ? direction : default;

    private bool TryUnitRail(BrepEdgeId id, BrepVertexId from, Vector3d axis, double radius, double reach, Vector3d inward)
    {
        var edge = GetEdge(id);
        if (OtherVertex(id, from) is not { } other || BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
            { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true })
            return false;
        var direction = GetVertex(other).Point.OffsetFrom(GetVertex(from).Point);
        return direction.Dot(inward) > radius + reach && (direction.Cross(inward).Length <= reach) &&
            (Math.Abs(Math.Abs(axis.Dot(inward)) - 1) <= reach / radius);
    }

    private bool BoresClearSecondRound(BrepFaceId earlier, Frame3d axis, double radius, double reach)
    {
        var count = 0;
        for (var i = 0; i < _faces.Length; i++)
        {
            if (i == earlier.Index || _faces[i].SurfaceLabel is not CylinderFaceLabel bore)
                continue;
            if (bore.Frame.ZAxis.Cross(axis.YAxis).Length * radius > reach ||
                !(bore.Frame.Origin.OffsetFrom(axis.Origin).Dot(axis.XAxis) + bore.Radius < -reach))
                return false;
            count++;
        }
        return count == 2;
    }

    private bool TryReadPlateRoundMitre(PlateRoundContinuation site, BrepFace second, Frame3d firstAxis, double firstLength,
        bool firstReversed, Frame3d secondAxis, double secondLength, bool secondReversed, double radius, Point3d bottom,
        Point3d top, double reach, CancellationToken token, [NotNullWhen(true)] out PlateRoundMitre? mitre)
    {
        mitre = null;
        token.ThrowIfCancellationRequested();
        var first = GetFace(site.FirstRound).Surface;
        var sections = SurfaceIntersections.IntersectCrossingCylinders(new(firstAxis, radius), new(0, 0, Math.PI / 2, firstLength),
            new(secondAxis, radius), new(0, 0, Math.PI / 2, secondLength), reach / 8);
        if (sections.Curves is not [var section] || !sections.Overlaps.IsEmpty || section.IsTangent ||
            !(section.LiftDeviationBound <= reach / 8))
            return false;
        foreach (var point in sections.Points)
            if (point.Point.OffsetFrom(bottom).Length > reach && point.Point.OffsetFrom(top).Length > reach)
                return false;

        var old = GetEdge(site.Joint);
        var (start, end) = old.StartVertex == site.NearBottom ? (bottom, top) : (top, bottom);
        var curve = section.Curve;
        var reverse = curve.Evaluate(curve.DomainStart).OffsetFrom(end).Length < curve.Evaluate(curve.DomainStart).OffsetFrom(start).Length;
        curve = Orient(curve);
        if (curve.Evaluate(old.Interval.Min).OffsetFrom(start).Length > reach || curve.Evaluate(old.Interval.Max).OffsetFrom(end).Length > reach)
            return false;
        var points = curve.ControlPoints.ToArray();
        points[0] = start;
        points[^1] = end;
        curve = BSplineCurve.FromControlNet(curve.Degree, points, curve.Knots, curve.Weights);
        var uvFirst = Orient(Map(section.FirstParameters, sections.FirstSurface.Spline, first, firstReversed));
        var uvSecond = Orient(Map(section.SecondParameters, sections.SecondSurface.Spline, second.Surface, secondReversed));
        if (!ProvesLift(uvFirst, first) || !ProvesLift(uvSecond, second.Surface))
            return false;
        mitre = new(curve, uvFirst, uvSecond);
        return true;

        BSplineCurve Orient(BSplineCurve source) => (reverse ? source.Reverse() : source).Reparameterize(old.Interval);

        bool ProvesLift(BSplineCurve uv, BSplineSurface support) => curve.TryBoundLiftGap(uv, support, out var gap, old.Interval,
            resolution: reach / 64, sufficientBound: reach / 4, cancellationToken: token) && gap <= reach / 4;

        static BSplineCurve Map(BSplineCurve uv, BSplineSurface source, BSplineSurface target, bool reversed) =>
            RechartPlateRoundCurve(uv, new(source.ActiveSurfaceBounds, target.ActiveSurfaceBounds, SwapAxes: true,
                ReverseU: reversed, ReverseV: true));
    }
}
