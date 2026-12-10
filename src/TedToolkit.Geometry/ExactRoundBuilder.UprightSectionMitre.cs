// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts blend/blend_corner/section_mitre.rs::section_mitre_curve (SolidCore #23151).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal readonly record struct UprightSectionMitreSide(ProceduralBlendSurface3d Form, ParameterInterval LocalU,
        double WallEndU, bool PlaneIsFirst);

    internal sealed record UprightSectionMitre(BSplineCurve Curve, BSplineCurve2d FirstTrim, BSplineCurve2d SecondTrim,
        double FirstLift, double SecondLift);

    internal static bool TryFitUprightSectionMitre(UprightSectionMitreSide first, UprightSectionMitreSide second,
        Point3d wallEnd, double tolerance, [NotNullWhen(true)] out UprightSectionMitre? mitre,
        CancellationToken cancellationToken = default)
    {
        const int initialSpans = 8;
        const int maximumDepth = 5;
        mitre = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || !wallEnd.IsFinite ||
            !TryReadUprightMitreSide(first, tolerance, out var a, out var planeA, out var inwardA, out var radius) ||
            !TryReadUprightMitreSide(second, tolerance, out var b, out var planeB, out var inwardB, out var otherRadius) ||
            radius != otherRadius || inwardA.Dot(inwardB) <= 0 || inwardA.Cross(inwardB).Length > 1e-10 ||
            Math.Abs(planeB.Origin.GetSignedProjection(planeA.Origin, inwardA)) > tolerance / 64 ||
            Math.Abs(wallEnd.GetSignedProjection(planeA.Origin, inwardA) - radius) > tolerance / 64)
            return false;

        var roomA = ((RoundedInterval)tolerance).TightSubtract(first.Form.FormDeviationBound).Low;
        var roomB = ((RoundedInterval)tolerance).TightSubtract(second.Form.FormDeviationBound).Low;
        if (!(roomA > 0 && roomB > 0))
            return false;
        var stationAgreement = Math.Min(Math.Min(roomA, roomB) / 64,
            1e-11 * (1 + wallEnd.MaximumMagnitude + radius));
        if (!TrySolve(1, first.WallEndU, second.WallEndU, out var last, wallEnd))
            return false;

        var station = new MitreStation[initialSpans + 1];
        station[^1] = last;
        for (var i = initialSpans - 1; i >= 0; i--)
        {
            var seed = station[i + 1];
            if (!TrySolve(i / (double)initialSpans, seed.AlongA, seed.AlongB, out station[i]))
                return false;
        }

        List<double> breaks = [0];
        List<Point3d> points = [station[0].Point];
        List<Point2d> firstTrim = [new(station[0].AlongA, Across(first, 0))];
        List<Point2d> secondTrim = [new(station[0].AlongB, Across(second, 0))];
        var totalA = 0d;
        var totalB = 0d;
        for (var i = 0; i < initialSpans; i++)
            if (!Fit(i / (double)initialSpans, (i + 1d) / initialSpans, station[i], station[i + 1], 0))
                return false;

        var knots = SurfaceIntersections.ClampedKnots(breaks, 3);
        mitre = new(new(3, points.ToArray(), knots), new(3, firstTrim.ToArray(), knots), new(3, secondTrim.ToArray(), knots),
            totalA, totalB);
        return true;

        bool Fit(double from, double to, MitreStation start, MitreStation end, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var width = to - from;
            var third = width / 3;
            var xyz = new[]
            {
                start.Point, start.Point.Along(start.Rate, third), end.Point.Along(end.Rate, -third), end.Point,
            };
            var uvA = ReadMitreTrim(first, from, to, start.AlongA, end.AlongA, start.RateA, end.RateA);
            var uvB = ReadMitreTrim(second, from, to, start.AlongB, end.AlongB, start.RateB, end.RateB);
            if (!TryFitPiece(from, to, xyz, uvA, uvB))
            {
                return depth < maximumDepth && Read(.5, out var middle) &&
                    Fit(from, from + width * .5, start, middle, depth + 1) &&
                    Fit(from + width * .5, to, middle, end, depth + 1);
            }

            breaks.Add(to);
            points.AddRange(xyz.AsSpan(1));
            firstTrim.AddRange(uvA.AsSpan(1));
            secondTrim.AddRange(uvB.AsSpan(1));
            return true;

            bool Read(double fraction, out MitreStation sample) => TrySolve(from + fraction * width,
                double.Lerp(start.AlongA, end.AlongA, fraction), double.Lerp(start.AlongB, end.AlongB, fraction), out sample);
        }

        bool TryFitPiece(double from, double to, Point3d[] xyz, Point2d[] uvA, Point2d[] uvB)
        {
            if (uvA.Any(uv => !first.LocalU.Contains(uv.X) || !first.Form.Domain.V.Contains(uv.Y)) ||
                uvB.Any(uv => !second.LocalU.Contains(uv.X) || !second.Form.Domain.V.Contains(uv.Y)))
                return false;

            // All three splines share the physical section clock, including exact held end positions.
            // Enclose each stored form lift over the complete span and then charge its certified form deviation.
            double[] knots = [from, from, from, from, to, to, to, to];
            var space = new BSplineCurve(3, xyz, knots);
            var domain = new ParameterInterval(from, to);
            if (!CurveGapQueries.TryBoundLiftGapInDomain(space, new BSplineCurve2d(3, uvA, knots), first.Form.NurbsForm,
                    first.Form.Domain, domain, roomA, cancellationToken, out var gapA, usePolynomialPieces: true) ||
                !CurveGapQueries.TryBoundLiftGapInDomain(space, new BSplineCurve2d(3, uvB, knots), second.Form.NurbsForm,
                    second.Form.Domain, domain, roomB, cancellationToken, out var gapB, usePolynomialPieces: true))
                return false;
            var liftA = ((RoundedInterval)gapA).TightAdd(first.Form.FormDeviationBound).High;
            var liftB = ((RoundedInterval)gapB).TightAdd(second.Form.FormDeviationBound).High;
            if (!(liftA <= tolerance && liftB <= tolerance))
                return false;
            totalA = Math.Max(totalA, liftA);
            totalB = Math.Max(totalB, liftB);
            return true;
        }

        bool TrySolve(double t, double ua, double ub, out MitreStation sample, Point3d? heldEnd = null)
        {
            sample = default;
            var va = Across(first, t);
            var vb = Across(second, t);
            for (var step = 0; step < 24; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!first.LocalU.Contains(ua) || !second.LocalU.Contains(ub))
                    return false;
                var (p, du, dv) = a.EvaluateWithDerivatives(ua, va);
                var (q, dw, ds) = b.EvaluateWithDerivatives(ub, vb);
                if (!du.TryGetLengthAndDirection(out var speedA, out var tangentA) ||
                    !dw.TryGetLengthAndDirection(out var speedB, out var tangentB) ||
                    !double.IsFinite(speedA) || !double.IsFinite(speedB))
                    return false;
                var delta = p.OffsetFrom(q);
                var rank = inwardA.Dot(tangentA.Cross(tangentB));
                if (!(Math.Abs(rank) > 1e-8) || Math.Abs(tangentA.Dot(inwardA)) > 1e-8 ||
                    Math.Abs(tangentB.Dot(inwardA)) > 1e-8 || Math.Abs(delta.Dot(inwardA)) > stationAgreement)
                    return false;
                if (delta.Length <= stationAgreement)
                {
                    if (heldEnd is { } held && (p.OffsetFrom(held).Length > stationAgreement ||
                        q.OffsetFrom(held).Length > stationAgreement))
                        return false;

                    // Differentiate the same two-variable equation to get the Hermite rates.
                    // Neighboring pieces share these rates even when one piece is subdivided.
                    var crossA = dv.Scale(first.PlaneIsFirst ? 1 : -1);
                    var crossB = ds.Scale(second.PlaneIsFirst ? 1 : -1);
                    var rhs = crossB.Subtract(crossA);
                    if (Math.Abs(rhs.Dot(inwardA)) > stationAgreement)
                        return false;
                    var rateA = inwardA.Dot(rhs.Cross(tangentB)) / rank / speedA;
                    var rateB = inwardA.Dot(rhs.Cross(tangentA)) / rank / speedB;
                    // The final held wall station can lie on the chart boundary. A roundoff-sized
                    // tangent in the wrong direction would put its preceding Hermite control outside.
                    if (heldEnd.HasValue)
                    {
                        rateA = KeepHeldEndRateInDomain(ua, rateA, speedA, first.Form.Domain.U);
                        rateB = KeepHeldEndRateInDomain(ub, rateB, speedB, second.Form.Domain.U);
                    }
                    var firstRate = du.Scale(rateA).Add(crossA);
                    var secondRate = dw.Scale(rateB).Add(crossB);
                    var rate = firstRate.Scale(.5).Add(secondRate.Scale(.5));
                    if (!rate.IsFinite || !double.IsFinite(rateA) || !double.IsFinite(rateB) ||
                        firstRate.Subtract(secondRate).Length > stationAgreement)
                        return false;
                    sample = new(heldEnd ?? p.Along(delta, -.5), ua, ub, rate, rateA, rateB);
                    return sample.Point.IsFinite;
                }
                if (heldEnd.HasValue)
                    return false;
                ua -= inwardA.Dot(delta.Cross(tangentB)) / rank / speedA;
                ub -= inwardA.Dot(delta.Cross(tangentA)) / rank / speedB;
            }
            return false;
        }

        double KeepHeldEndRateInDomain(double u, double rate, double speed, ParameterInterval domain) =>
            Math.Abs(rate * speed) <= stationAgreement &&
            (u == domain.Min && rate > 0 || u == domain.Max && rate < 0) ? 0 : rate;
    }

    private readonly record struct MitreStation(Point3d Point, double AlongA, double AlongB,
        Vector3d Rate, double RateA, double RateB);

    private static bool TryReadUprightMitreSide(UprightSectionMitreSide side, double tolerance,
        [NotNullWhen(true)] out CircularRoundSurface3d? round, [NotNullWhen(true)] out PlanarSurface3d? plane,
        out Vector3d inward, out double radius)
    {
        round = null;
        plane = null;
        inward = default;
        radius = 0;
        if (!side.Form.HasVerifiedSplineForm || side.Form.Definition is not CircularRoundSurface3d { RadiusLaw: null } definition ||
            side.Form.ParameterMap != ProceduralBlendParameterMap.Identity || side.Form.HasSectionContinuation ||
            side.Form.Domain.V != new ParameterInterval(0, 1) || !(side.LocalU.Length > 0) ||
            !side.Form.Domain.U.Contains(side.LocalU.Min) || !side.Form.Domain.U.Contains(side.LocalU.Max) ||
            !side.LocalU.Contains(side.WallEndU))
            return false;

        var flat = side.PlaneIsFirst ? definition.First : definition.Second;
        var upright = side.PlaneIsFirst ? definition.Second : definition.First;
        radius = Math.Abs(flat.SignedOffset);
        if (!(radius > tolerance && double.IsFinite(radius) && radius == Math.Abs(upright.SignedOffset)) ||
            flat.Surface is not PlanarSurface3d affine || !affine.Normal.TryNormalizeDirection(out var normal) ||
            upright.Surface is not BSplineSurface { Weights.IsEmpty: true } wall ||
            (wall.DegreeU, wall.DegreeV) is not ((1, 3) or (3, 1)) ||
            wall.ControlPoints.Length > 128)
            return false;

        // The legacy wall charts may put the extrusion direction in U or V.
        var profileFirst = wall.DegreeV == 1 ? wall : wall.SwapUV();
        if (!TryReadExtrusionRate(profileFirst, tolerance / 64, out var rate) ||
            !rate.TryNormalizeDirection(out var axis) || axis.Cross(normal).Length > 1e-10)
            return false;
        inward = normal.Scale(Math.Sign(flat.SignedOffset));
        round = definition;
        plane = affine;
        return true;
    }

    private static double Across(UprightSectionMitreSide side, double t) => side.PlaneIsFirst ? t : 1 - t;

    private static Point2d[] ReadMitreTrim(UprightSectionMitreSide side, double from, double to,
        double atStart, double atEnd, double rateStart, double rateEnd)
    {
        var third = (to - from) / 3;
        return
        [
            new(atStart, Across(side, from)),
            new(Math.FusedMultiplyAdd(third, rateStart, atStart), Across(side, from + third)),
            new(Math.FusedMultiplyAdd(-third, rateEnd, atEnd), Across(side, to - third)),
            new(atEnd, Across(side, to)),
        ];
    }
}
