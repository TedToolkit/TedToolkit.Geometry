// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Prepares the two real rail crossings and the narrow band intersection in SolidCore #23835.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal readonly record struct PocketCrossingStation(Point3d Point, double LineClock, double RingClock);

    internal sealed record PocketRoundRailCrossing(Brep Walls, Brep Boss, BrepFaceId Floor, BrepFaceId Wall, BrepFaceId Torus,
        BrepEdgeId Line, BrepEdgeId Circle, PocketCrossingStation First, PocketCrossingStation Last, BSplineCurve Seam,
        BSplineCurve2d OnWall, BSplineCurve2d OnTorus, double WallLift, double TorusLift, double Radius, double AnalyticDebit);

    internal bool TryPreparePocketRoundRailCrossing(ReadOnlySpan<BrepEdgeRound> walls, BrepEdgeId boss, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out PocketRoundRailCrossing? prepared)
    {
        prepared = null;
        token.ThrowIfCancellationRequested();
        if (walls.Length != 4 || (uint)boss.Index >= (uint)_edges.Length ||
            (_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (13, 27, 18, 15) ||
            !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        var radius = walls[0].Radius;
        if (!(radius > Math.Max(tolerance, 1e-12) && double.IsFinite(radius)))
            return false;

        try
        {
            if (!TryReadOriginalPocketBossRail(boss, out var floor, out _, out var support, out var hole, out _) ||
                !TryRoundRectangularPocketFloor(walls, tolerance, token, out var roundedWalls, out _) ||
                !TryReadOverlappingPocketRail(roundedWalls, floor, support, radius, tolerance, token, out var line, out var wall,
                    out var alongX, out var sign, out var level, out var width, out var halfSpan, out var arithmetic, out var debit))
                return false;

            token.ThrowIfCancellationRequested();
            if (!ExactRoundBuilder.TryInsertCircularRound(this, boss, radius, out var roundedBoss, out var torus, tolerance) ||
                roundedBoss.GetLoop(hole).Edges is not [var inner] ||
                !roundedWalls.HasPocketPairedLift(line, tolerance, token) || !roundedBoss.HasPocketPairedLift(inner.Edge, tolerance, token) ||
                !TryReadCrossingSupport(roundedWalls, wall, roundedBoss, torus, support, radius, alongX, sign, level, arithmetic))
                return false;

            var floorZ = roundedWalls.GetFace(floor).Plane!.Origin.Z;
            var center = alongX ? support.Frame.Origin.Y : support.Frame.Origin.X;
            var points = new Point3d[5];
            for (var i = 0; i < points.Length; i++)
            {
                var inward = width * (i * (4 - i)) / 6;
                var across = Math.FusedMultiplyAdd((i - 2) * .5, halfSpan, center);
                var height = i == 2 ? width * width / (3 * radius) : 0;
                points[i] = new(alongX ? sign * (level + inward) : across,
                    alongX ? across : sign * (level + inward), floorZ + height);
            }
            var seam = new BSplineCurve(4, points, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1]);
            if (!TryReadPocketCrossingStation(roundedWalls, line, roundedBoss, inner.Edge, points[0], arithmetic, out var first) ||
                !TryReadPocketCrossingStation(roundedWalls, line, roundedBoss, inner.Edge, points[^1], arithmetic, out var last) ||
                first.LineClock == last.LineClock || first.RingClock == last.RingClock ||
                Math.Abs(last.RingClock - first.RingClock) >= roundedBoss.GetEdge(inner.Edge).Interval.Length / 16 ||
                !TryProvePocketCrossingLift(roundedWalls, wall, line, first.LineClock, last.LineClock, seam, tolerance, arithmetic, token,
                    out var onWall, out var wallLift) ||
                !TryProvePocketCrossingLift(roundedBoss, torus, inner.Edge, first.RingClock, last.RingClock, seam, tolerance, arithmetic, token,
                    out var onTorus, out var torusLift))
                return false;

            prepared = new(roundedWalls, roundedBoss, floor, wall, torus, line, inner.Edge, first, last, seam, onWall, onTorus,
                wallLift, torusLift, radius, debit);
            return true;
        }
        catch (Exception exception) when (exception is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadOverlappingPocketRail(Brep walls, BrepFaceId floor, CylinderFaceLabel boss, double radius, double tolerance,
        CancellationToken token, out BrepEdgeId line, out BrepFaceId wall, out bool alongX, out int sign, out double level,
        out double width, out double halfSpan, out double arithmetic, out double debit)
    {
        line = default;
        wall = default;
        alongX = false;
        sign = 0;
        level = width = halfSpan = debit = 0;
        var scale = Math.Max(1, walls._vertices.Max(vertex => vertex.Point.MaximumMagnitude));
        arithmetic = Math.BitIncrement(CertifiedGeometry.Gamma(1024) * scale);
        var owner = walls.GetFace(floor);
        if (!(arithmetic > 0 && arithmetic < tolerance / 16) || owner is not { Plane: { } plane, Loops: [var outside, _] } ||
            walls.GetLoop(outside).Edges is not [_, _, _, _])
            return false;

        var center = boss.Frame.Origin;
        var radial = boss.Radius + radius;
        if (!ExactVectorAlignment.HasExactOffset(boss.Radius, radial, radius))
            return false;
        foreach (var use in walls.GetLoop(outside).Edges)
        {
            token.ThrowIfCancellationRequested();
            var edge = walls.GetEdge(use.Edge);
            if (edge.Curve is not LineSegment3d straight || straight.Start.Z != plane.Origin.Z || straight.End.Z != plane.Origin.Z ||
                (straight.Start.X == straight.End.X) == (straight.Start.Y == straight.End.Y))
                return false;
            var x = straight.Start.X == straight.End.X;
            var from = x ? center.X : center.Y;
            var limit = x ? straight.Start.X : straight.Start.Y;
            var directed = Math.Sign(limit - from);
            if (directed == 0)
                return false;
            var distance = ((RoundedInterval)(directed * limit)).TightSubtract(directed * from);
            var overlap = ((RoundedInterval)radial).TightSubtract(distance);
            if (overlap.High < -arithmetic)
                continue;

            // The source band check compares against the solver's approximation tolerance. Keep
            // this small-lens proof only where the signed band width is resolved within that scale.
            if (sign != 0 || x && directed > 0 || !(overlap.Low > 64 * arithmetic &&
                    overlap.High < Math.Min(2 * Tolerance, radius / 128)) ||
                walls.GetRadialEdgeUses(use.Edge) is not [var a, var b] || a.Face == b.Face || a.Face != floor && b.Face != floor)
                return false;

            var across0 = x ? straight.Start.Y : straight.Start.X;
            var across1 = x ? straight.End.Y : straight.End.X;
            var lateral = x ? center.Y : center.X;
            var entry = radial - directed * (limit - from);
            var run = Math.Sqrt(entry * (2 * radial - entry));
            if (!(run > 0 && double.IsFinite(run)) || !(Math.Min(across0, across1) + arithmetic < lateral - run &&
                lateral + run < Math.Max(across0, across1) - arithmetic))
                return false;

            // u = width*(1-s²)/2 is the horizontal movement away from the original wall rail.
            // The true rise u²/(r+sqrt(r²-u²)) exceeds u²/(2r) by at most u⁴/(2r³).
            var u = overlap.TightMultiply(.5);
            var r = (RoundedInterval)radius;
            var denominator = r.TightMultiply(r).TightMultiply(r).TightMultiply(2);
            var error = u.Square().Square().TightDivide(denominator);
            if (!(error.High <= arithmetic))
                return false;
            sign = directed;
            alongX = x;
            level = directed * limit;
            width = entry;
            halfSpan = run;
            debit = error.High;
            line = use.Edge;
            wall = a.Face == floor ? b.Face : a.Face;
        }
        return sign != 0;
    }

    private static bool TryReadCrossingSupport(Brep walls, BrepFaceId wall, Brep ring, BrepFaceId torus, CylinderFaceLabel boss,
        double radius, bool alongX, int sign, double level, double arithmetic)
    {
        var wallFace = walls.GetFace(wall);
        var roundFace = ring.GetFace(torus);
        if (wallFace.SurfaceLabel is not CylinderFaceLabel cylinder || cylinder.Radius != radius ||
            roundFace.SurfaceLabel is not TorusFaceLabel round || round.MinorRadius != radius ||
            Math.Abs(round.Frame.ZAxis.Z) != 1 || (alongX ? Math.Abs(cylinder.Frame.ZAxis.Y) : Math.Abs(cylinder.Frame.ZAxis.X)) != 1 ||
            !wallFace.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, radius)) ||
            !roundFace.Surface.LiesOnAnalyticSupport(new TorusSurface3d(round.Frame, round.MajorRadius, radius, round.TubeStartRadians)))
            return false;

        var c = cylinder.Frame.Origin;
        var t = round.Frame.Origin;
        var b = boss.Frame.Origin;
        return Math.Abs(sign * (alongX ? c.X : c.Y) - level) <= arithmetic && Math.Abs(c.Z - t.Z) <= arithmetic &&
            Math.Abs(t.X - b.X) <= arithmetic && Math.Abs(t.Y - b.Y) <= arithmetic &&
            Math.Abs(round.MajorRadius - (boss.Radius + radius)) <= arithmetic;
    }

    private static bool TryReadPocketCrossingStation(Brep walls, BrepEdgeId line, Brep ring, BrepEdgeId circle, Point3d point,
        double arithmetic, out PocketCrossingStation station)
    {
        station = default;
        var straight = walls.GetEdge(line);
        var curved = ring.GetEdge(circle);
        var foot = ((LineSegment3d)straight.Curve).ClosestPointTo(point);
        if (!(straight.Interval.Min < foot.Parameter && foot.Parameter < straight.Interval.Max) ||
            !CurveGapQueries.TryBoundPointDistance(foot.Point, point, out var lineGap) || lineGap > arithmetic ||
            curved.Curve.SolvePoint(point, new(CurvePointQuery.Intersect, arithmetic), curved.Interval) is not [var hit] || hit.IsRange ||
            !(curved.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < curved.Interval.Max) ||
            !CurveGapQueries.TryBoundPointDistance(hit.Point, point, out var ringGap) || ringGap > arithmetic)
            return false;
        station = new(point, foot.Parameter, hit.Parameters.Min);
        return true;
    }

    private static bool TryProvePocketCrossingLift(Brep body, BrepFaceId face, BrepEdgeId rail, double first, double last, BSplineCurve seam,
        double tolerance, double arithmetic, CancellationToken token, [NotNullWhen(true)] out BSplineCurve2d? parameters, out double lift)
    {
        parameters = null;
        lift = 0;
        var owner = body.GetFace(face);
        var chart = owner.Surface.ActiveSurfaceBounds;
        var uses = body.GetRadialEdgeUses(rail).ToArray().Where(use => use.Face == face).ToArray();
        if (uses is not [var use] || body.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve is not { } uv ||
            !body.GetEdge(rail).Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd))
            return false;

        var a = uv.Evaluate(first);
        var b = uv.Evaluate(last);
        if (owner.SurfaceLabel is TorusFaceLabel)
        {
            // The two floor crossings bracket one authored angular knot. A single UV polynomial
            // blends the two angular clocks and can lift off the torus between its fit stations.
            var between = new ParameterInterval(a.X, b.X);
            if (owner.Surface.KnotsU.ToArray().Distinct().Where(knot => between.Min < knot && knot < between.Max).ToArray() is not [var turn] ||
                !TryProject(.5, a, b, .5, out var middle) || Math.Abs(middle.X - turn) > arithmetic)
                return false;
            middle = new(turn, middle.Y, 0);
            if (!TryFit(new(0, .5), a, middle, out var left, out var gapLeft) ||
                !TryFit(new(.5, 1), middle, b, out var right, out var gapRight))
                return false;
            parameters = BSplineCurve2d.FromPolynomialFit(BSplineCurve.JoinExtension(left, right));
            lift = Math.Max(gapLeft, gapRight);
            return true;
        }

        if (!TryFit(new(0, 1), a, b, out var whole, out lift))
            return false;
        parameters = BSplineCurve2d.FromPolynomialFit(whole);
        return true;

        bool TryProject(double t, Point3d from, Point3d to, double fraction, out Point3d point)
        {
            token.ThrowIfCancellationRequested();
            point = default;
            var seed = new Point2d(double.Lerp(from.X, to.X, fraction), double.Lerp(from.Y, to.Y, fraction));
            if (!owner.Surface.TryDropPointFromSeed(seam.Evaluate(t), chart, chart.Clamp(seed), out var drop) || drop.Distance > arithmetic)
                return false;
            point = new(drop.Parameters.X, drop.Parameters.Y, 0);
            return true;
        }

        bool TryFit(ParameterInterval range, Point3d from, Point3d to, [NotNullWhen(true)] out BSplineCurve? fit, out double bound)
        {
            fit = null;
            bound = 0;
            Span<Point3d> samples = [from, default, default, default, to];
            Span<double> times = [range.Min, default, default, default, range.Max];
            for (var i = 1; i < samples.Length - 1; i++)
            {
                var fraction = i / 4d;
                times[i] = range.Evaluate(fraction);
                if (!TryProject(times[i], from, to, fraction, out samples[i]))
                    return false;
            }
            var lifted = BSplineCurve.Interpolate(samples, times, degree: 4);
            foreach (var point in lifted.ControlPoints)
                if (!chart.Contains(new Point2d(point.X, point.Y)))
                    return false;
            if (!CurveGapQueries.TryBoundLiftGapInDomain(seam, lifted, owner.NurbsForm, chart, range, tolerance, token,
                    out bound, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(bound <= tolerance))
                return false;
            fit = lifted;
            return true;
        }
    }
}
