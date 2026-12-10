// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the factored cylindrical crease graph and split End of blend_corner/rollover.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct BoreLedgeSection(BSplineCurve Curve, BSplineCurve First, BSplineCurve Second);
    private sealed record BoreLedgeSecondGeometry(SurfaceSplineForm Torus, StraightRoundPatch Straight,
        BoreLedgeSection OnBore, BoreLedgeSection OnCliff, BoreLedgeSection Seam);

    private static bool TryBuildBoreLedgeSecondGeometry(Brep body, BoreLedgePairSite site, ConvexBoreLedgeRound pass,
        double limit, CancellationToken token, [NotNullWhen(true)] out BoreLedgeSecondGeometry? geometry)
    {
        geometry = null;
        var r1 = site.Convex.Radius;
        var r2 = site.Concave.Radius;
        var major = r1 + r2;
        var reach = limit / 10;
        var convex = body.GetEdge(pass.TopRail);
        var boreRail = body.GetEdge(pass.BoreRail);
        var w = body.GetVertex(site.Corner).Point;
        var p = body.GetVertex(convex.StartVertex!.Value).Point;
        var q = body.GetVertex(boreRail.StartVertex!.Value).Point;
        var front = body.GetFace(site.Front).Plane!;
        var ledge = body.GetFace(site.Top).Plane!;
        var boreHost = body.GetFace(site.Bore);
        var cliffHost = body.GetFace(site.Cliff);
        if (body.GetFace(pass.Round).SurfaceLabel is not CylinderFaceLabel first || first.Radius != r1 ||
            boreHost.SurfaceLabel is not CylinderFaceLabel bore || cliffHost.Plane is not { } wall ||
            !body.GetVertex(convex.EndVertex!.Value).Point.OffsetFrom(p).TryNormalizeDirection(out var railDirection) ||
            !TryReadPlaneNormal(front, out var frontNormal) || !TryReadPlaneNormal(wall, out var wallNormal) ||
            !TryReadPlaneNormal(ledge, out var ledgeNormal))
            return false;

        var axis = first.Frame.ZAxis.Scale(Math.CopySign(1, first.Frame.ZAxis.Dot(railDirection)));
        var towardFront = axis.Scale(-1);
        var frontRate = frontNormal.Dot(axis);
        if (Math.Abs(frontRate) < 1 - 1e-10 || Math.Abs(wallNormal.Dot(axis)) * (r1 + r2) > reach ||
            bore.Frame.ZAxis.Cross(axis).Length * (bore.Radius + r1) > reach)
            return false;
        var onFront = first.Frame.Origin.Along(axis, front.Origin.OffsetFrom(first.Frame.Origin).Dot(frontNormal) / frontRate);
        var origin = onFront.Along(axis, r2);
        if (!Frame3d.TryCreateFromStep(origin, axis, p.OffsetFrom(onFront), out var frame) ||
            q.OffsetFrom(onFront).Dot(frame.YAxis) <= reach ||
            !BoreRolloverSeamDirection(body, site, towardFront, reach))
            return false;
        var torus = SurfaceSplineForm.Create(new TorusFaceLabel(frame, major, r2, -Math.PI), new(0, 0, Math.PI / 2, Math.PI / 2));

        var boreAxis = bore.Frame.ZAxis;
        var boreStation = bore.Frame.Origin.Along(boreAxis, origin.OffsetFrom(bore.Frame.Origin).Dot(axis) / boreAxis.Dot(axis));
        var offset = origin.OffsetFrom(boreStation);
        var axisDistance = bore.Radius + r1;
        if (Math.Abs(offset.Length - axisDistance) > reach || !offset.TryNormalizeDirection(out var startRadial))
            return false;
        var seamOffset = w.OffsetFrom(boreStation);
        var seamBase = seamOffset.Subtract(boreAxis.Scale(seamOffset.Dot(boreAxis)));
        if (Math.Abs(seamBase.Length - bore.Radius) > reach || !seamBase.TryNormalizeDirection(out var seamRadial) ||
            !seamRadial.Subtract(startRadial.Scale(startRadial.Dot(seamRadial))).TryNormalizeDirection(out var bend))
            return false;
        var turn = Math.Atan2(startRadial.Cross(seamRadial).Length, startRadial.Dot(seamRadial));
        var wallOffset = w.OffsetFrom(onFront);
        var splitRadius = wallOffset.Cross(axis).Length;
        if (Math.Abs(wallOffset.Dot(axis)) > reach ||
            !(turn > 0 && turn < Math.PI / 2 && splitRadius > r1 + limit && splitRadius < major - limit))
            return false;

        Point3d CylinderGraph(double fraction)
        {
            var angle = fraction * turn;
            var (sine, cosine) = Math.SinCos(angle);
            var surface = boreStation.Along(startRadial.Scale(cosine).Add(bend.Scale(sine)), bore.Radius);
            // The factor sin(angle / 2) carries the one-sided height through the inner tangency.
            var root = 2 * Math.Sqrt(axisDistance * bore.Radius) * Math.Sin(angle / 2);
            var rho = double.Hypot(r1, root);
            return surface.Along(towardFront, root * Math.Sqrt((major + r2 - rho) / (rho + r1)));
        }

        var split = CylinderGraph(1);
        if (!NearBoreRollover(split, w.Along(axis, r2 - Math.Sqrt((splitRadius - r1) * (major + r2 - splitRadius))), reach) ||
            split.OffsetFrom(w).Cross(axis).Length > reach || !(split.OffsetFrom(w).Dot(axis) > limit))
            return false;
        var zeroAxialNormal = wallNormal.Subtract(axis.Scale(wallNormal.Dot(axis)));
        if (!zeroAxialNormal.TryNormalizeDirection(out var normal))
            return false;
        var distance = wall.Origin.OffsetFrom(origin).Dot(wallNormal) / normal.Dot(wallNormal);
        var foot = origin.Along(normal, distance);
        var ruler = towardFront.Cross(normal);
        ruler = ruler.Scale(Math.CopySign(1, ruler.Dot(frame.XAxis)));
        var from = split.OffsetFrom(foot).Dot(ruler);
        var to = Math.Sqrt((major - Math.Abs(distance)) * (major + Math.Abs(distance)));
        if (!(Math.Abs(distance) < r1 - limit && from > 0 && to > from && double.Hypot(distance, from) > r1 + limit))
            return false;

        Point3d WallGraph(double fraction)
        {
            var u = double.Lerp(from, to, fraction);
            var rho = double.Hypot(distance, u);
            return foot.Along(ruler, u).Along(towardFront, Math.Sqrt((rho - r1) * (major + r2 - rho)));
        }

        if (!NearBoreRollover(WallGraph(0), split, reach))
            return false;
        var boreSeed = BoreLedgeSeamSeed(body, site.Bore, site.Seam, w);
        var wallSeed = BoreLedgeSeamSeed(body, site.Cliff, site.Seam, w);
        if (!TryFitBoreLedgeSection(CylinderGraph, boreHost, boreSeed, torus, towardFront, limit, token, out var boreSection) ||
            !TryFitBoreLedgeSection(t => t == 0 ? split : WallGraph(t), cliffHost, wallSeed, torus, towardFront, limit, token, out var wallSection))
            return false;
        var line = new BSplineCurve(1, [w, split], [0, 0, 1, 1]);
        var uvBore = BoreRolloverLinearProjection(boreHost, boreSeed, w, split, reach);
        var uvWall = BoreRolloverLinearProjection(cliffHost, wallSeed, w, split, reach);
        if (!ProvesBoreRolloverLift(line, uvBore, boreHost.Surface, limit, token) ||
            !ProvesBoreRolloverLift(line, uvWall, cliffHost.Surface, limit, token))
            return false;

        if (!body.TryTraceRollingBallSpine(pass.Remainder, r2, out var spine) ||
            !spine.TryEvaluate(body.GetEdge(pass.Remainder).Interval.Midpoint, out var station))
            return false;
        var topOffset = Math.CopySign(r2, station.Center.OffsetFrom(ledge.Origin).Dot(ledgeNormal));
        var frontOffset = Math.CopySign(r2, station.Center.OffsetFrom(front.Origin).Dot(frontNormal));
        var start = torus.Spline.Evaluate(torus.ModeledDomain.U.Min, torus.ModeledDomain.V.Min);
        if (!TryCreateStraightRound(new(ledge, topOffset), new(front, frontOffset), start, body.GetVertex(site.FarCorner).Point,
                out var straight, limit))
            return false;
        var straightAxis = straight.Centerline.End.OffsetFrom(straight.Centerline.Start);
        if (!straightAxis.TryNormalizeDirection(out var unit) || station.Center.OffsetFrom(straight.Centerline.Start).Cross(unit).Length > reach)
            return false;
        geometry = new(torus, straight, boreSection, wallSection, new(line, uvBore, uvWall));
        return true;
    }

    private static bool BoreRolloverSeamDirection(Brep body, BoreLedgePairSite site, Vector3d towardFront, double limit)
    {
        var seam = body.GetEdge(site.Seam);
        if (seam.StartVertex is not { } a || seam.EndVertex is not { } b || a == b ||
            a != site.Corner && b != site.Corner || !HasBoreLedgePair(body, site.Seam, site.Bore, site.Cliff))
            return false;
        var from = body.GetVertex(a).Point;
        var to = body.GetVertex(b).Point;
        var away = a == site.Corner ? to.OffsetFrom(from) : from.OffsetFrom(to);
        return away.Dot(towardFront) > limit && away.Cross(towardFront).Length <= limit && FollowsBoxSegment(seam, from, to, limit);
    }

    private static bool TryFitBoreLedgeSection(Func<double, Point3d> station, BrepFace host, Point2d seed,
        SurfaceSplineForm torus, Vector3d height, double limit, CancellationToken token, out BoreLedgeSection section)
    {
        section = default;
        for (var spans = 32; spans <= 64; spans *= 2)
        {
            token.ThrowIfCancellationRequested();
            var positions = new Point3d[3 * spans + 1];
            var first = new Point3d[positions.Length];
            var second = new Point3d[positions.Length];
            for (var i = 0; i < positions.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var point = positions[i] = station(i / (3d * spans));
                first[i] = EmbedBoreRolloverUv(ReadBoreRolloverTorusUv(torus, point, limit / 10));
                second[i] = EmbedBoreRolloverUv(ProjectBoreRollover(host, seed, point, limit / 10));
            }
            var spatial = FitBoreRolloverCubics(positions, spans);
            var torusUv = FitBoreRolloverCubics(first, spans);
            var hostUv = FitBoreRolloverCubics(second, spans);
            if (!BoreRolloverUvsInside(torusUv, torus.ModeledDomain) ||
                !BoreRolloverUvsInside(hostUv, host.ModeledDomain ?? host.Surface.ActiveSurfaceBounds) ||
                !Rises(spatial, height, limit / 10) || !ProvesBoreRolloverLift(spatial, torusUv, torus.Spline, limit, token) ||
                !ProvesBoreRolloverLift(spatial, hostUv, host.Surface, limit, token))
                continue;
            section = new(spatial, torusUv, hostUv);
            return true;
        }
        return false;

        static bool Rises(BSplineCurve curve, Vector3d direction, double tolerance)
        {
            for (var i = 1; i < curve.ControlPoints.Length; i++)
                if (curve.ControlPoints[i].OffsetFrom(curve.ControlPoints[i - 1]).Dot(direction) < -tolerance)
                    return false;
            return true;
        }
    }

    private static Point2d ReadBoreRolloverTorusUv(SurfaceSplineForm torus, Point3d point, double reach)
    {
        var label = (TorusFaceLabel)torus.Label;
        var local = label.Frame.ToLocal(point);
        var azimuth = Math.Atan2(local.Y, local.X);
        var tube = Math.Atan2(-local.Z, label.MajorRadius - double.Hypot(local.X, local.Y));
        var uv = torus.ToSplineParameters(torus.AnalyticChart.Domain.Clamp(new Point2d(azimuth, tube)));
        return NearBoreRollover(torus.Spline.Evaluate(uv.X, uv.Y), point, reach) ? uv :
            throw new ArithmeticException("A bounded ledge crest station missed its torus.");
    }

    private static Point2d BoreLedgeSeamSeed(Brep body, BrepFaceId id, BrepEdgeId seam, Point3d corner)
    {
        var face = body.GetFace(id);
        var use = body.GetRadialEdgeUses(seam).ToArray().Single(use => use.Face == id);
        var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
        var range = body.GetEdge(seam).Interval;
        return new[] { trim.Evaluate(range.Min), trim.Evaluate(range.Max) }
            .Select(uv => face.Surface.ActiveSurfaceBounds.Clamp(new Point2d(uv.X, uv.Y)))
            .MinBy(uv => face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(corner).Length);
    }

    private static Point2d ProjectBoreRollover(BrepFace host, Point2d seed, Point3d point, double reach) =>
        host.Surface.TryProjectNear(point, seed, reach, out var foot) ? foot.Parameters :
            throw new ArithmeticException("A ledge crest station missed its held support.");

    private static BSplineCurve BoreRolloverLinearProjection(BrepFace host, Point2d seed, Point3d a, Point3d b, double reach) =>
        new(1, [EmbedBoreRolloverUv(ProjectBoreRollover(host, seed, a, reach)), EmbedBoreRolloverUv(ProjectBoreRollover(host, seed, b, reach))], [0, 0, 1, 1]);

    private static BSplineCurve FitBoreRolloverCubics(Point3d[] stations, int spans)
    {
        var controls = new Point3d[3 * spans + 1];
        var knots = new double[3 * spans + 5];
        controls[0] = stations[0];
        for (var span = 0; span < spans; span++)
        {
            var i = 3 * span;
            var a = stations[i];
            var p = stations[i + 1];
            var q = stations[i + 2];
            var b = stations[i + 3];
            controls[i + 1] = Interpolate(a, p, q, b);
            controls[i + 2] = Interpolate(b, q, p, a);
            controls[i + 3] = b;
            Array.Fill(knots, (span + 1d) / spans, i + 4, 3);
        }
        knots[^1] = 1;
        return new(3, controls, knots);

        static Point3d Interpolate(Point3d a, Point3d p, Point3d q, Point3d b) =>
            a.Along(p.OffsetFrom(a).Scale(3).Add(q.OffsetFrom(a).Scale(-1.5)).Add(b.OffsetFrom(a).Scale(1d / 3)), 1);
    }

    private static bool BoreRolloverUvsInside(BSplineCurve curve, Bounds2d domain)
    {
        foreach (var p in curve.ControlPoints)
            if (!domain.Contains(new Point2d(p.X, p.Y)))
                return false;
        return true;
    }

    private static bool ProvesBoreRolloverLift(BSplineCurve spatial, BSplineCurve uv, BSplineSurface surface,
        double limit, CancellationToken token) => spatial.TryBoundLiftGap(uv, surface, out var gap,
        resolution: limit / 64, sufficientBound: limit, cancellationToken: token) && gap <= limit;

    private static Point3d EmbedBoreRolloverUv(Point2d value) => new(value.X, value.Y, 0);
    private static bool NearBoreRollover(Point3d a, Point3d b, double limit) => a.OffsetFrom(b).Length <= limit;
}
