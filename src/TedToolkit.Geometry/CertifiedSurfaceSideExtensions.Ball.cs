// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spherical triangle caps and circular-isocurve solve in surface/extend/ball.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CertifiedSurfaceExtensions
{
    private const double RelativeBallStop = 1e-12;

    private static CertifiedSurfaceSidesExtension? ExtendBallPatch(ISurface3d original, BallPatchSurface3d patch,
        Bounds2d domain, double distance, SurfaceBoundarySides asked, List<double> offsets, CancellationToken cancellationToken)
    {
        var world = patch.Spline;
        if (ReadSplineDomain(world) != domain)
            throw new ArgumentException("A ball patch extension uses the spline's active knot rectangle.", nameof(domain));
        var states = ClassifySourceSides(world, null, domain, SurfaceBoundarySides.All);
        var poleIndex = Array.FindIndex(states, static side => side.Status == CertifiedSideExtensionStatus.Collapsed);
        if (poleIndex < 0)
            return null;
        var pole = states[poleIndex].Side;
        var alongU = IsUSide(pole);
        var edge = SideCoordinate(domain, alongU, IsLowSide(pole));
        var far = SideCoordinate(domain, alongU, !IsLowSide(pole));
        var across = alongU ? domain.V : domain.U;
        var center = patch.Label.Center;
        var radius = patch.Label.Radius;
        var local = world.InBallFrame(center);
        var p = EvaluateAt(local, alongU, edge, across.Midpoint);
        var a = EvaluateAt(local, alongU, far, across.Min);
        var b = EvaluateAt(local, alongU, far, across.Max);
        if (!p.TryNormalizeDirection(out var axis))
            return Failed(pole, CertifiedSurfaceExtensionStatus.DistanceNotCertified);
        var spread = OppositeEdgeAngle(p, a, b);
        var first = Perpendicular(a, axis);
        var last = Perpendicular(b, axis);
        var longitude = first.AngleTo(last);
        if (!(first.Length > 0 && last.Length > 0 && longitude > 0 && longitude < Math.PI &&
            spread > 0 && spread < Math.PI))
            return Failed(pole, CertifiedSurfaceExtensionStatus.DistanceNotCertified);

        var construction = 0d;
        for (var i = 0; i < states.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var side = states[i].Side;
            if ((asked & side) == 0)
            {
                states[i] = new(side, CertifiedSideExtensionStatus.NotAsked);
                continue;
            }
            if (side == pole)
            {
                states[i] = new(side, CertifiedSideExtensionStatus.Collapsed);
                continue;
            }
            var away = IsUSide(side) == alongU;
            var cap = away ? .5 * radius * (Math.PI - spread) : .25 * radius * (Math.Tau - longitude);
            try
            {
                var step = ExtendBallSide(world, center, axis, side, Math.Min(distance, cap),
                    away ? double.PositiveInfinity : .5 * (Math.Tau - longitude));
                if (step.Status == CertifiedSurfaceExtensionStatus.BelowParameterResolution)
                {
                    states[i] = new(side, CertifiedSideExtensionStatus.Unchanged);
                    continue;
                }
                if (step.Status != CertifiedSurfaceExtensionStatus.Extended)
                    return Failed(side, step.Status, step.Workable);
                world = step.Spline!;
                construction = Math.Max(construction, step.Error);
                states[i] = new(side, step.TurnCapped || cap < distance ? CertifiedSideExtensionStatus.UpToLimit :
                    CertifiedSideExtensionStatus.Extended, step.Length);
            }
            catch (ArithmeticException)
            {
                return Failed(side, CertifiedSurfaceExtensionStatus.DistanceNotCertified);
            }
        }

        if (ReferenceEquals(world, patch.Spline))
            return new(original, domain, domain, states);
        var support = new SphereSurface3d(Frame3d.Identity.Translate(center.OffsetFrom(default)), radius);
        if (!world.LiesOnAnalyticSupport(support) || !BallPatchSurface3d.TryCreate(world, patch.Label, out var grown))
            return Failed(states.First(static side => side.Length is not null).Side, CertifiedSurfaceExtensionStatus.DistanceNotCertified);
        ISurface3d result = grown;
        for (var i = offsets.Count - 1; i >= 0; i--)
            result = new OffsetSurface3d(result, offsets[i]);
        return new(result, ReadSplineDomain(world), domain, states, constructionError: construction,
            lengthMeasuredOnBasis: offsets.Count > 0);

        CertifiedSurfaceSidesExtension Failed(SurfaceBoundarySides side, CertifiedSurfaceExtensionStatus status,
            double? workable = null) => new(original, domain, domain, [], failure: new(side, status, workable));
    }

    private static BallSideTrial ExtendBallSide(BSplineSurface world, Point3d center, Vector3d axis,
        SurfaceBoundarySides side, double target, double turn)
    {
        var alongU = IsUSide(side);
        var low = IsLowSide(side);
        var domain = ReadSplineDomain(world);
        var local = world.InBallFrame(center);
        var (boundary, inside, sign, least, range) = local.BallStep(alongU, low);
        var mid = (alongU ? domain.V : domain.U).Midpoint;
        var jointUv = At(boundary);
        var halfUv = At((alongU ? domain.U : domain.V).Midpoint);
        var otherUv = At(SideCoordinate(domain, alongU, !low));
        var x0 = EvaluateAt(local, alongU, boundary, mid);
        var middle = local.Evaluate(halfUv.X, halfUv.Y);
        var other = local.Evaluate(otherUv.X, otherUv.Y);
        if (!middle.OffsetFrom(other).Cross(x0.Subtract(middle.OffsetFrom(default))).TryNormalizeDirection(out var normal))
            return new(CertifiedSurfaceExtensionStatus.DistanceNotCertified);
        var circleCenter = normal.Scale(normal.Dot(x0));
        var u0 = x0.Subtract(circleCenter);
        var radius = u0.Length;
        var flat = Perpendicular(x0, axis);
        var limited = false;
        var first = Probe(least);
        if (first is { } shortest && shortest.Length > target * (1 + RelativeBallStop))
        {
            // The stored surface's least step must be proved past the requested length.
            if (TryEnclose(least, shortest, out _, out _, out var minimum) && minimum.Low > target)
                return new(CertifiedSurfaceExtensionStatus.BelowParameterResolution);
        }

        var lower = 0d;
        var upper = double.PositiveInfinity;
        var longest = 0d;
        var step = Math.Max(least, range);
        for (var i = 0; i < 60; i++)
        {
            var value = step == least ? first : Probe(step);
            if (value is not { } sample || sample.Ratio >= 1)
            {
                upper = step;
                break;
            }
            if (lower > 0 && sample.Length - longest <= RelativeBallStop * sample.Length)
                return RefusedWithReach(CertifiedSurfaceExtensionStatus.DistanceNotCertified, lower);
            (lower, longest) = (step, sample.Length);
            step *= 2;
        }
        if (double.IsFinite(upper))
        {
            for (var i = 0; i < 200; i++)
            {
                step = Math.Max(least, double.Lerp(lower, upper, .5));
                if (!(lower < step && step < upper))
                    break;
                var candidate = step == least ? first : Probe(step);
                if (candidate is not { } sample)
                {
                    upper = step;
                    continue;
                }
                if (Math.Abs(sample.Ratio - 1) <= RelativeBallStop || step == least && sample.Ratio > 1)
                    return Certify(step, sample, step == least);
                if (sample.Ratio < 1)
                    (lower, longest) = (step, sample.Length);
                else
                    upper = step;
            }
            if (Probe(upper) is { } sampled && Math.Abs(sampled.Ratio - 1) <= RelativeBallStop)
                return Certify(upper, sampled, upper == least);
        }
        var status = limited ? CertifiedSurfaceExtensionStatus.NonpositiveWeight : CertifiedSurfaceExtensionStatus.DistanceNotCertified;
        return RefusedWithReach(status, lower);

        Point2d At(double parameter) => alongU ? new(parameter, mid) : new(mid, parameter);

        BallProbe? Probe(double e)
        {
            var end = boundary + sign * e;
            var (sample, _, weightLimited) = local.BuildBallBoundary(alongU, low, boundary, inside, end);
            limited |= weightLimited;
            if (sample is null)
                return null;
            var x1 = EvaluateAt(sample, alongU, end, mid);
            var u1 = x1.Subtract(circleCenter);
            var phi = Math.Atan2(normal.Dot(u0.Cross(u1)), u0.Dot(u1));
            if (phi < 0)
                phi += Math.Tau;
            var length = radius * phi;
            var angular = flat.AngleTo(Perpendicular(x1, axis));
            var ratio = Math.Max(length / target, angular / turn);
            return double.IsFinite(ratio) ? new(length, angular, ratio) : null;
        }

        BallSideTrial Certify(double e, BallProbe probe, bool leastStep)
        {
            if (!TryEnclose(e, probe, out var surface, out var construction, out var measured))
                return new(CertifiedSurfaceExtensionStatus.DistanceNotCertified);
            var turnCapped = probe.Angle / turn > probe.Length / target;
            var goal = turnCapped || leastStep ? probe.Length : target;
            var length = measured.Hull(goal);
            var width = length.TightSubtract(length.Low).High;
            if (!(width <= RelativeAnalyticRoundingLimit * goal && construction <= RelativeAnalyticRoundingLimit * goal))
                return new(CertifiedSurfaceExtensionStatus.DistanceNotCertified);
            var across = new SurfaceSideLength(length.Low, length.High, 0, width, true, 0);
            return new(CertifiedSurfaceExtensionStatus.Extended, surface, across, construction, turnCapped);
        }

        BallSideTrial RefusedWithReach(CertifiedSurfaceExtensionStatus status, double step)
        {
            if (step > 0 && Probe(step) is { } sample && Certify(step, sample, leastStep: true).Length is { Lower: > 0 } length)
                return new(status, Workable: length.Lower);
            return new(status);
        }

        bool TryEnclose(double e, BallProbe probe, out BSplineSurface? surface, out double construction, out Interval measured)
        {
            var end = boundary + sign * e;
            (surface, construction, _) = world.BuildBallBoundary(alongU, low, boundary, inside, end);
            measured = default;
            return surface is not null && EncloseCircle(surface, otherUv, halfUv, jointUv, At(end), center, normal,
                probe.Length / radius, construction, out measured);
        }
    }

    private static Vector3d EvaluateAt(BSplineSurface surface, bool alongU, double parameter, double transverse) =>
        (alongU ? surface.Evaluate(parameter, transverse) : surface.Evaluate(transverse, parameter)).OffsetFrom(default);

    private static Vector3d Perpendicular(Vector3d point, Vector3d axis) => point.Subtract(axis.Scale(point.Dot(axis)));

    private static double OppositeEdgeAngle(Vector3d pole, Vector3d a, Vector3d b)
    {
        var normal = a.Cross(b);
        var largest = Math.Max(pole.AngleTo(a), pole.AngleTo(b));
        var foot = normal.Scale(normal.Dot(pole)).Subtract(pole.Scale(normal.Dot(normal)));
        if (a.Cross(foot).Dot(normal) >= 0 && foot.Cross(b).Dot(normal) >= 0)
            largest = Math.Max(largest, Math.PI - Math.Atan2(Math.Abs(normal.Dot(pole)), pole.Cross(normal).Length));
        return largest;
    }

    private readonly record struct BallProbe(double Length, double Angle, double Ratio);

    private readonly record struct BallSideTrial(CertifiedSurfaceExtensionStatus Status, BSplineSurface? Spline = null,
        SurfaceSideLength? Length = null, double Error = 0, bool TurnCapped = false, double? Workable = null);
}
