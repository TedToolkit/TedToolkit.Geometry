// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Contact boundaries on the authored guide and the certified full closed-rim form.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct ClosedRimContactRail(BSplineCurve Curve, ICurve3d StockTrim, BSplineCurve2d RoundTrim);

    private sealed record ClosedRimRails(ClosedRimContactRail FirstWall, ClosedRimContactRail SecondWall,
        ClosedRimContactRail FirstCap, ClosedRimContactRail SecondCap, BSplineCurve Rib, BSplineCurve2d RibTrim,
        Point3d CapTip, Point3d CapMid, Point3d WallMid, bool CapIsFirst);

    private static bool TryBuildClosedRimRails(Brep stock, PreparedClosedRimMitre prepared, Point2d retainedWallStart,
        Point2d retainedWallEnd, CancellationToken token, [NotNullWhen(true)] out ClosedRimRails? result)
    {
        result = null;
        var guide = stock.GetEdge(prepared.Rim);
        var form = prepared.Form;
        var wall = stock.GetFace(prepared.Wall);
        var cap = stock.GetFace(prepared.Cap);
        if (guide.Curve is not BSplineCurve { Degree: 3, ControlPoints.Length: 4, Weights.IsEmpty: true } profile ||
            cap.Plane is not { } plane || !form.HasVerifiedSplineForm ||
            form.Definition is not CircularRoundSurface3d { RadiusLaw: null } round ||
            !ReferenceEquals(round.Leader, guide.Curve) || !form.Domain.U.HasSameBounds(guide.Interval) ||
            !plane.Normal.TryNormalizeDirection(out var normal) ||
            !wall.Surface.ActiveSurfaceBounds.Contains(retainedWallStart) ||
            !wall.Surface.ActiveSurfaceBounds.Contains(retainedWallEnd))
            return false;
        var capIsFirst = ReferenceEquals(round.First.Surface, plane);
        if (!ReferenceEquals(capIsFirst ? round.First.Surface : round.Second.Surface, plane))
            return false;
        var capV = capIsFirst ? 0d : 1d;
        var wallV = 1 - capV;
        var first = prepared.Mitre.FirstTrim;
        var second = prepared.Mitre.SecondTrim;
        var firstCapUv = first.Evaluate(0);
        var secondCapUv = second.Evaluate(0);
        var mid = guide.Interval.Midpoint;
        if (!(firstCapUv.X > guide.Interval.Min && firstCapUv.X < mid &&
            secondCapUv.X > mid && secondCapUv.X < guide.Interval.Max) ||
            firstCapUv.Y != capV || secondCapUv.Y != capV ||
            first.Evaluate(1) != new Point2d(guide.Interval.Min, wallV) ||
            second.Evaluate(1) != new Point2d(guide.Interval.Max, wallV))
            return false;

        var wallRangeA = new ParameterInterval(guide.Interval.Min, mid);
        var wallRangeB = new ParameterInterval(mid, guide.Interval.Max);
        var capRangeA = new ParameterInterval(firstCapUv.X, mid);
        var capRangeB = new ParameterInterval(mid, secondCapUv.X);
        var wallShift = prepared.SeamPoint.OffsetFrom(profile.ControlPoints[0]);
        var wallControls = Array.ConvertAll(profile.ControlPoints.ToArray(), point => point.Along(wallShift, 1));
        if (wallControls[0] != prepared.SeamPoint || wallControls[^1] != prepared.SeamPoint)
            return false;
        var translated = new BSplineCurve(3, wallControls, profile.Knots);
        var wallMid = translated.Evaluate(mid);
        var middleUv = new Point2d(double.Lerp(retainedWallStart.X, retainedWallEnd.X, .5),
            double.Lerp(retainedWallStart.Y, retainedWallEnd.Y, .5));
        var capTip = prepared.Mitre.Curve.Evaluate(0);
        var formMid = form.NurbsForm.Evaluate(mid, capV);
        var capMid = formMid.Along(normal, -formMid.GetSignedProjection(plane.Origin, normal));

        var proof = prepared.ProofBudget / 2;
        var wallA = translated.Extract(wallRangeA);
        var wallB = translated.Extract(wallRangeB);
        if (!TryCertifyRoundIsocurve(wallA, form.NurbsForm.CreateIsoCurveAtV(wallV, wallRangeA), wallRangeA, form, proof, token, out _) ||
            !TryCertifyRoundIsocurve(wallB, form.NurbsForm.CreateIsoCurveAtV(wallV, wallRangeB), wallRangeB, form, proof, token, out _) ||
            !TryBuildCap(capRangeA, capTip, capMid, out var capA) ||
            !TryBuildCap(capRangeB, capMid, capTip, out var capB))
            return false;

        // The regular middle rib shares the prepared form's full section clock with the two sides.
        var middleIso = form.NurbsForm.CreateIsoCurveAtU(mid);
        if (!capIsFirst)
            middleIso = middleIso.Reverse();
        var ribPoints = middleIso.ControlPoints.ToArray();
        ribPoints[0] = capMid;
        ribPoints[^1] = wallMid;
        var rib = new BSplineCurve(middleIso.Degree, ribPoints, middleIso.Knots, middleIso.Weights);
        var sectionClock = new ParameterInterval(0, 1);
        if (!TryCertifyRoundIsocurve(rib, middleIso, sectionClock, form, proof, token, out _))
            return false;

        result = new(
            new(wallA, ClosedRimLinearUv(wallRangeA, retainedWallStart, middleUv), RoundIso(wallRangeA, wallV)),
            new(wallB, ClosedRimLinearUv(wallRangeB, middleUv, retainedWallEnd), RoundIso(wallRangeB, wallV)),
            capA, capB, rib, ClosedRimLinearUv(sectionClock, new(mid, capV), new(mid, wallV)),
            capTip, capMid, wallMid, capIsFirst);
        return true;

        bool TryBuildCap(ParameterInterval range, Point3d start, Point3d finish, out ClosedRimContactRail result)
        {
            result = default;
            var iso = form.NurbsForm.CreateIsoCurveAtV(capV, range);
            var points = iso.ControlPoints.ToArray();
            for (var i = 0; i < points.Length; i++)
                points[i] = points[i].Along(normal, -points[i].GetSignedProjection(plane.Origin, normal));
            points[0] = start;
            points[^1] = finish;

            var uv = new Point2d[points.Length];
            for (var i = 0; i < points.Length; i++)
            {
                if (!plane.TryDropPoint(points[i], out var dropped) || dropped.Distance > proof / 8 ||
                    !cap.Surface.ActiveSurfaceBounds.Contains(dropped.Parameters))
                    return false;
                uv[i] = dropped.Parameters;
            }
            var curve = new BSplineCurve(iso.Degree, points, iso.Knots, iso.Weights);
            if (!TryCertifyRoundIsocurve(curve, iso, range, form, proof, token, out _))
                return false;

            ICurve3d lift;
            if (iso.Weights.IsEmpty)
                lift = new BSplineCurve2d(iso.Degree, uv, iso.Knots);
            else
            {
                var controls = new HomogeneousPoint2d[uv.Length];
                for (var i = 0; i < uv.Length; i++)
                    controls[i] = new(new(uv[i].X * iso.Weights[i], uv[i].Y * iso.Weights[i]), iso.Weights[i]);
                lift = new HomogeneousBSplineCurve2d(iso.Degree, controls, iso.Knots);
            }
            result = new(curve, lift, RoundIso(range, capV));
            return true;
        }

        static BSplineCurve2d RoundIso(ParameterInterval range, double v) =>
            ClosedRimLinearUv(range, new(range.Min, v), new(range.Max, v));
    }

    private static BSplineCurve2d ClosedRimLinearUv(ParameterInterval range, Point2d start, Point2d end) =>
        new(1, [start, end], [range.Min, range.Min, range.Max, range.Max]);
}
