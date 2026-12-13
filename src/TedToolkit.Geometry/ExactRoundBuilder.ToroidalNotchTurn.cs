// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the analytic section of the two rolling-ball supports in SolidCore's notch turn.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record ToroidalNotchTurn(ConicalNotchTurnTrace BetweenRounds, ConicalNotchTurnTrace BetweenRoundAndWall,
        ToroidalNotchSocket HeldSide);

    internal readonly record struct ToroidalNotchSocket(BrepEdgeId Edge, double Parameter, Point3d Point,
        double SpatialGap, double TorusLift, double NotchLift);

    internal sealed record PreparedToroidalNotchTurns(BSplineSurface OuterRound, BSplineSurface NotchRound,
        BSplineSurface InnerRound, ToroidalNotchTurn First, ToroidalNotchTurn Second, ToroidalNotchRims Rims,
        ToroidalNotchRails Rails);

    internal static bool TryPrepareToroidalNotchTurns(Brep body, BrepFaceId cap, BrepFaceId torus, BrepFaceId notch,
        double radius, double tolerance, [NotNullWhen(true)] out PreparedToroidalNotchTurns? result,
        CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        var room = Math.Min(tolerance, body.Tolerance / 16);
        if (!(room > 0 && double.IsFinite(room) && radius > 32 * room && double.IsFinite(radius)) ||
            cap == torus || cap == notch || torus == notch || !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            (uint)cap.Index >= (uint)body.Faces.Length || (uint)torus.Index >= (uint)body.Faces.Length ||
            (uint)notch.Index >= (uint)body.Faces.Length || body.GetFace(cap) is not { Plane: { } plane, Loops.Length: 2 } ||
            body.GetFace(torus).SurfaceLabel is not TorusFaceLabel ring ||
            body.GetFace(notch).SurfaceLabel is not CylinderFaceLabel cut ||
            !IsToroidalNotchVertical(ring.Frame.ZAxis) || !IsToroidalNotchVertical(cut.Frame.ZAxis) ||
            !IsToroidalNotchVertical(plane.Normal) || plane.AxisU.Z != 0 || plane.AxisV.Z != 0 ||
            plane.Origin.Z != ring.Frame.Origin.Z || ring.MajorRadius <= ring.MinorRadius || ring.MinorRadius <= 2 * radius)
            return false;

        try
        {
            if (!TryReadToroidalNotchRims(body, cap, torus, notch, out var rims))
                return false;
            var notchFace = body.GetFace(notch).NurbsForm;
            var z = plane.Origin.Z;
            var tube = ring.MinorRadius;
            var reducedTube = tube - radius;
            var sectionOffset = Math.Sqrt((reducedTube - radius) * (reducedTube + radius));
            var outerMajor = ring.MajorRadius + sectionOffset;
            var innerMajor = ring.MajorRadius - sectionOffset;
            var notchMajor = cut.Radius + radius;
            var terminalZ = radius * tube / reducedTube;
            var terminalRho = ring.MajorRadius + tube * sectionOffset / reducedTube;
            var middleRho = outerMajor + radius;
            var betweenAxes = ToroidalNotchHorizontal(cut.Frame.Origin, ring.Frame.Origin);
            if (!betweenAxes.TryGetLengthAndDirection(out var separation, out var axis))
                return false;
            var transverse = new Vector3d(-axis.Y, axis.X, 0);
            var scale = Math.Max(1, Math.Max(separation, outerMajor + notchMajor));
            var rankGuard = CertifiedGeometry.Gamma(64) * scale;
            // Both sections meet transversely on the entire radius range. Below the notch rail
            // the other support is the original wall, whose section radius stays constant.
            if (!(cut.Radius > rankGuard && outerMajor > notchMajor && innerMajor > radius &&
                radius < terminalZ && terminalZ < 2 * radius &&
                outerMajor + notchMajor - separation > rankGuard &&
                terminalRho + cut.Radius - separation > rankGuard &&
                separation - (middleRho - cut.Radius) > rankGuard))
                return false;

            if (ReadToroidalNotchCapChain(body, cap, torus, rims.Outer, rims.Meridian, ring.Frame,
                    ring.MajorRadius + tube, z, closed: false, cancellationToken) is not { } outerClock ||
                ReadToroidalNotchCapChain(body, cap, torus, rims.Inner, rims.Meridian, ring.Frame,
                    ring.MajorRadius - tube, z, closed: true, cancellationToken) is not { } innerClock ||
                ReadToroidalNotchCylinderRow(body, cap, notch, rims.Notch, cut, z, cancellationToken) is not { } notchClock ||
                MakeToroidalNotchRound(outerClock, ring.Frame.Origin, ring.MajorRadius + tube, outerMajor, z,
                    sectionOffset / reducedTube, radius / reducedTube, radius) is not { } outerRound ||
                MakeToroidalNotchRound(innerClock, ring.Frame.Origin, ring.MajorRadius - tube, innerMajor, z,
                    -sectionOffset / reducedTube, radius / reducedTube, radius) is not { } innerRound ||
                MakeToroidalNotchRound(notchClock, cut.Frame.Origin, cut.Radius, notchMajor, z, -1, 0, radius)
                    is not { } notchRound)
                return false;

            var fitRoom = ((RoundedInterval)room).TightMultiply(.75).Low;
            if (BuildTurn(-1) is not { } first || BuildTurn(1) is not { } second || first.HeldSide.Edge == second.HeldSide.Edge ||
                !TryBuildToroidalNotchRails(body, cap, torus, notch, outerRound, notchRound, innerRound,
                    first, second, rims, z + terminalZ, room, cancellationToken, out var rails))
                return false;
            result = new(outerRound, notchRound, innerRound, first, second, rims, rails);
            return true;

            ToroidalNotchTurn? BuildTurn(double branch)
            {
                var x = Meet(outerMajor, notchMajor, 0, branch);
                var p = Meet(middleRho, cut.Radius, radius, branch);
                var s = Meet(terminalRho, cut.Radius, terminalZ, branch);
                var fitsFirst = TryProveToroidalNotchSocket(body, torus, notch, rims.FirstSide, s, out var firstSocket);
                var fitsSecond = TryProveToroidalNotchSocket(body, torus, notch, rims.SecondSide, s, out var secondSocket);
                if (fitsFirst == fitsSecond ||
                    !TryFitConicalTurnTrace(Upper, outerRound, notchRound, outerRound.ActiveSurfaceBounds.U, fitRoom,
                        cancellationToken, out var upper) ||
                    !TryFitConicalTurnTrace(Lower, outerRound, notchFace, outerRound.ActiveSurfaceBounds.U, fitRoom,
                        cancellationToken, out var lower) ||
                    !TryCertifyToroidalNotchTrace(upper, outerRound, notchRound, x, p, room, cancellationToken, out var certifiedUpper) ||
                    !TryCertifyToroidalNotchTrace(lower, outerRound, notchFace, p, s, room, cancellationToken, out var certifiedLower) ||
                    certifiedUpper.FirstTrim.Evaluate(1, SplineKnotSide.Left) != certifiedLower.FirstTrim.Evaluate(0))
                    return null;
                return new(certifiedUpper, certifiedLower, fitsFirst ? firstSocket : secondSocket);

                ConicalTurnStation? Upper(double clock)
                {
                    // An angle stays regular at both the cap and notch-wall tangencies.
                    var sectionAngle = Math.PI / 2 * clock;
                    var offset = radius * Math.Sin(sectionAngle);
                    var halfSin = Math.Sin(sectionAngle / 2);
                    var point = clock == 0 ? x : clock == 1 ? p :
                        Meet(outerMajor + offset, notchMajor - offset, 2 * radius * halfSin * halfSin, branch);
                    return Station(point, notchRound, clock == 0 ? 0 : null, clock == 0 ? 0 : clock == 1 ? 1 : null);
                }

                ConicalTurnStation? Lower(double clock)
                {
                    var height = double.Lerp(radius, terminalZ, clock);
                    var offset = Math.Sqrt((2 * radius - height) * height);
                    var point = clock == 0 ? p : clock == 1 ? s : Meet(outerMajor + offset, cut.Radius, height, branch);
                    return Station(point, notchFace, clock == 1 ? 1 : null, null);
                }

                ConicalTurnStation? Station(Point3d point, BSplineSurface other, double? firstV, double? otherV) =>
                    TryReadToroidalNotchUv(outerRound, outerClock, ring.Frame.Origin, point, firstV, room, out var a) &&
                    TryReadToroidalNotchUv(other, notchClock, cut.Frame.Origin, point, otherV, room, out var b)
                        ? new(point, a, b) : null;
            }

            Point3d Meet(double firstRadius, double secondRadius, double height, double branch)
            {
                var station = (separation * separation + firstRadius * firstRadius - secondRadius * secondRadius) / (2 * separation);
                var sum = firstRadius + secondRadius;
                var difference = firstRadius - secondRadius;
                var side = Math.Sqrt((sum - separation) * (sum + separation) *
                    (separation - difference) * (separation + difference)) / (2 * separation);
                return new Point3d(ring.Frame.Origin.X, ring.Frame.Origin.Y, z + height)
                    .Along(axis, station).Along(transverse, branch * side);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryCertifyToroidalNotchTrace(ConicalNotchTurnTrace trace, BSplineSurface first, BSplineSurface second,
        Point3d start, Point3d end, double room, CancellationToken token,
        [NotNullWhen(true)] out ConicalNotchTurnTrace? result)
    {
        result = null;
        var range = new ParameterInterval(0, 1);
        var curve = trace.Curve;
        var a = trace.FirstTrim;
        var b = trace.SecondTrim;
        if (!range.HasSameBounds(curve.DomainStart, curve.DomainEnd) ||
            !range.HasSameBounds(a.DomainStart, a.DomainEnd) || !range.HasSameBounds(b.DomainStart, b.DomainEnd) ||
            curve.Evaluate(range.Min) != start || curve.Evaluate(range.Max, SplineKnotSide.Left) != end)
            return false;

        if (Prove(curve, a, first, range, out var firstBound) && Prove(curve, b, second, range, out var secondBound))
        {
            result = trace with { FirstLift = firstBound, SecondLift = secondBound };
            return true;
        }

        // The fitter joined cubic Bezier segments with a shared endpoint and three copies of every
        // internal knot. Replay the exact stored controls on each cell to avoid enclosing across
        // a rational surface knot with the full trace's control hull.
        const int degree = 3;
        var breaks = curve.Knots.ToArray().Distinct().ToList();
        if (curve.Degree != degree || !curve.Weights.IsEmpty || a.Degree != degree || b.Degree != degree ||
            breaks.Count < 2 || breaks[0] != range.Min || breaks[^1] != range.Max ||
            curve.ControlPoints.Length != (breaks.Count - 1) * degree + 1 ||
            a.ControlPoints.Length != curve.ControlPoints.Length || b.ControlPoints.Length != curve.ControlPoints.Length ||
            !curve.Knots.SequenceEqual(a.Knots) || !curve.Knots.SequenceEqual(b.Knots) ||
            !curve.Knots.SequenceEqual(SurfaceIntersections.ClampedKnots(breaks, degree)))
            return false;

        firstBound = secondBound = 0;
        for (var i = 1; i < breaks.Count; i++)
        {
            token.ThrowIfCancellationRequested();
            var piece = new ParameterInterval(breaks[i - 1], breaks[i]);
            if (!(piece.Length > 0))
                return false;
            var index = (i - 1) * degree;
            var knots = SurfaceIntersections.ClampedKnots([piece.Min, piece.Max], degree);
            var xyz = new BSplineCurve(degree, curve.ControlPoints.Slice(index, degree + 1), knots);
            var uvA = new BSplineCurve2d(degree, a.ControlPoints.Slice(index, degree + 1), knots);
            var uvB = new BSplineCurve2d(degree, b.ControlPoints.Slice(index, degree + 1), knots);
            if (!Prove(xyz, uvA, first, piece, out var gapA) || !Prove(xyz, uvB, second, piece, out var gapB))
                return false;
            firstBound = Math.Max(firstBound, gapA);
            secondBound = Math.Max(secondBound, gapB);
        }
        result = trace with { FirstLift = firstBound, SecondLift = secondBound };
        return true;

        bool Prove(BSplineCurve model, BSplineCurve2d uv, BSplineSurface support, ParameterInterval clock, out double gap) =>
            CurveGapQueries.TryBoundLiftGapInDomain(model, uv, support, support.ActiveSurfaceBounds, clock, room,
                token, out gap, usePolynomialPieces: true) && gap <= room;
    }

    private static bool TryProveToroidalNotchSocket(Brep body, BrepFaceId torus, BrepFaceId notch, BrepEdgeId side,
        Point3d point, out ToroidalNotchSocket socket)
    {
        socket = default;
        var edge = body.GetEdge(side);
        var clock = edge.Interval;
        var limit = Math.Min(body.Tolerance, edge.Tolerance > 0 ? edge.Tolerance : body.Tolerance) / 2;
        if (!point.IsFinite || !(limit > 0 && double.IsFinite(limit)) ||
            body.GetRadialEdgeUses(side) is not [var a, var b] ||
            (a.Face, b.Face) != (torus, notch) && (a.Face, b.Face) != (notch, torus) ||
            body.ClosestPointOnEdge(side, point) is not { EdgeParameter: { } t } || !(clock.Min < t && t < clock.Max) ||
            !edge.Curve.TryBoundDistanceToPoint(new(t), point, out var spatial) || spatial > limit)
            return false;

        var constant = new BSplineCurve(1, [point, point], [clock.Min, clock.Min, clock.Max, clock.Max]);
        if (!Fits(a.Face == torus ? a : b, out var torusLift) || !Fits(a.Face == notch ? a : b, out var notchLift))
            return false;
        socket = new(side, t, point, spatial, torusLift, notchLift);
        return true;

        bool Fits(BrepEdgeUseReference use, out double lift)
        {
            lift = 0;
            var face = body.GetFace(use.Face);
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var uv = trim.ParameterCurve;
            if (trim.Edge != side || !clock.HasSameBounds(uv.DomainStart, uv.DomainEnd))
                return false;
            while (uv is BoundedUvCurve bounded)
                uv = bounded.Source;
            if (!constant.TryBoundLiftGapAt(uv, face.Surface, t, out var before, SplineKnotSide.Left) ||
                !constant.TryBoundLiftGapAt(uv, face.Surface, t, out var after, SplineKnotSide.Right))
                return false;
            lift = Math.Max(before.Max, after.Max);
            return lift <= limit;
        }
    }

    private static BSplineSurface? MakeToroidalNotchRound(BSplineCurve row, Point3d axis, double sourceRadius,
        double major, double z, double radialEnd, double heightEnd, double radius)
    {
        var weight = Math.Sqrt((1 - heightEnd) / 2);
        var profile = new[] { new Point2d(major, z),
            new Point2d(major + radius * radialEnd / (2 * weight * weight),
                z + radius + radius * (heightEnd - 1) / (2 * weight * weight)),
            new Point2d(major + radius * radialEnd, z + radius + radius * heightEnd) };
        var weights = new double[row.ControlPoints.Length * 3];
        var points = new Point3d[weights.Length];
        for (var i = 0; i < row.ControlPoints.Length; i++)
        {
            var radial = ToroidalNotchHorizontal(row.ControlPoints[i], axis).Divide(sourceRadius);
            var rowWeight = row.Weights.IsEmpty ? 1 : row.Weights[i];
            for (var j = 0; j < 3; j++)
            {
                points[3 * i + j] = new Point3d(axis.X, axis.Y, profile[j].Y).Along(radial, profile[j].X);
                weights[3 * i + j] = rowWeight * (j == 1 ? weight : 1);
            }
        }
        var form = new BSplineSurface(row.Degree, 2, points, row.Knots, [0, 0, 0, 1, 1, 1], weights);
        var center = Frame3d.Identity.Translate(new(axis.X, axis.Y, z + radius));
        return form.LiesOnAnalyticSupport(new ToroidalSurface3d(center, major, radius)) ? form : null;
    }

    private static bool TryReadToroidalNotchUv(BSplineSurface face, BSplineCurve clock, Point3d axis,
        Point3d point, double? fixedV, double room, out Point2d uv)
    {
        uv = default;
        var radial = ToroidalNotchHorizontal(point, axis);
        var cut = new Plane3d(axis, new(-radial.Y, radial.X, 0));
        var roots = clock.IntersectPlane(cut, coplanarTolerance: Math.Min(1e-12, room / 1024))
            .Where(hit => !hit.IsRange && ToroidalNotchHorizontal(hit.Point, axis).Dot(radial) > 0).ToArray();
        if (roots is not [var ray])
            return false;
        var u = ray.Parameters.Min;
        if (fixedV is { } v)
            uv = new(u, v);
        else
        {
            var height = new Plane3d(point, new(0, 0, 1));
            var intersections = face.CreateIsoCurveAtU(u).IntersectPlane(height, coplanarTolerance: Math.Min(1e-12, room / 1024))
                .Where(hit => !hit.IsRange).ToArray();
            if (intersections is not [var level])
                return false;
            uv = new(u, level.Parameters.Min);
        }
        return face.ActiveSurfaceBounds.Contains(uv) &&
            CurveGapQueries.TryBoundPointDistance(face.Evaluate(uv.X, uv.Y), point, out var gap) && gap <= room;
    }

    private static bool IsToroidalNotchVertical(Vector3d axis) => axis.X == 0 && axis.Y == 0 && Math.Abs(axis.Z) == 1;

    private static Vector3d ToroidalNotchHorizontal(Point3d point, Point3d axis) => new(point.X - axis.X, point.Y - axis.Y, 0);
}