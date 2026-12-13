// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports solidcore-step/src/assembly/tracked.rs for a spline carrying raw STEP pcurves.

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    internal static ICurve2d[] RetrackStepSplineBoundary(PeriodicSplineSurface3d surface,
        SurfaceParameterEdgeUse[] uses, ICurve2d[] raw)
    {
        if (surface.Spline is not BSplineSurface spline)
            return raw;

        var curves = raw;
        var periods = new Vector2d(surface.IsPeriodicU ? surface.DomainU.Length : 0,
            surface.IsPeriodicV ? surface.DomainV.Length : 0);
        for (var i = 0; i < uses.Length; i++)
        {
            var edge = uses[i].Edge;
            var walk = new NativeStepRetrack(spline, edge, periods);
            var seed = curves[i];
            var gap = walk.Gap(seed);
            if (!(gap > .1))
                continue;

            var before = (i + uses.Length - 1) % uses.Length;
            var after = (i + 1) % uses.Length;
            var start = TrackUseEnd(curves[before], uses[before].Edge.IsReversed, end: true);
            var end = TrackUseEnd(curves[after], uses[after].Edge.IsReversed, end: false);
            if (edge.IsReversed)
                (start, end) = (end, start);
            var forward = walk.Follow(seed, uses.Length > 1 ? end : null, backward: false);
            var backward = walk.Follow(seed, uses.Length > 1 ? start : null, backward: true);
            var forwardGap = forward is null ? double.PositiveInfinity : walk.Gap(forward);
            var backwardGap = backward is null ? double.PositiveInfinity : walk.Gap(backward);
            var better = forwardGap <= backwardGap ? forward : backward;
            if (better is not null && Math.Min(forwardGap, backwardGap) < gap &&
                TryInstallTrackedTrim(curves, uses, i, better, periods, out var installed))
                curves = installed;
        }
        return curves;
    }

    private sealed class NativeStepRetrack(BSplineSurface surface, SurfaceBoundaryEdge edge, Vector2d periods)
    {
        private const int FirstPieces = 64;
        private const int MaxNodes = 1024;
        private const int MaxRefinementDepth = 10;
        private const int MaxAdvanceDepth = 8;
        private const int NewtonSteps = 40;
        private const double MaximumStep = .5;
        private const double OffsetLimit = .02;
        private const double EndpointReach = .02;
        private const double EndpointAgreement = .1;
        private const double Fit = .001;
        private readonly Bounds2d _domain = surface.ActiveSurfaceBounds;

        internal double Gap(ICurve2d curve)
        {
            const int samples = 16;
            var gap = 0d;
            var interval = edge.Interval;
            for (var i = 0; i <= samples; i++)
            {
                var t = i == samples ? interval.Max : interval.Min + interval.Length * (i / (double)samples);
                if (t < curve.DomainStart || t > curve.DomainEnd)
                    continue;
                var uv = Fold(curve.Evaluate(t, SplineKnotSide.Left));
                if (_domain.Contains(uv))
                    gap = Math.Max(gap, Distance(surface.Evaluate(uv.X, uv.Y), EdgePoint(t)));
            }
            return gap;
        }

        internal BSplineCurve2d? Follow(ICurve2d seed, Point2d? neighbor, bool backward)
        {
            var interval = edge.Interval;
            if (!(interval.Min < interval.Max))
                return null;
            var (anchor, far, sign) = backward ? (interval.Max, interval.Min, -1d) : (interval.Min, interval.Max, 1d);
            var uv = seed.Evaluate(anchor, SplineKnotSide.Left);
            if (!MakeNode(anchor, uv, out var first))
                return null;

            var coarse = new List<TrackNode>(FirstPieces + 1) { first };
            for (var i = 1; i <= FirstPieces; i++)
            {
                var t = i == FirstPieces ? far : anchor + sign * interval.Length * (i / (double)FirstPieces);
                if (!Advance(coarse[^1], t, 0, coarse))
                    return null;
            }

            var requested = neighbor ?? seed.Evaluate(far, SplineKnotSide.Left);
            var end = coarse[^1];
            var other = new Point2d(requested.X + StepPeriodShift(end.Uv.X - requested.X, periods.X),
                requested.Y + StepPeriodShift(end.Uv.Y - requested.Y, periods.Y));
            if (Math.Abs(other.X - end.Uv.X) > EndpointReach * _domain.Width ||
                Math.Abs(other.Y - end.Uv.Y) > EndpointReach * _domain.Height ||
                Distance(Evaluate(other), Evaluate(end.Uv)) > EndpointAgreement ||
                !MakeNode(far, other, out var last))
                return null;
            coarse[^1] = last;
            if (backward)
                coarse.Reverse();

            var nodes = new List<TrackNode>(coarse.Count) { coarse[0] };
            for (var i = 1; i < coarse.Count; i++)
                if (!Refine(coarse[i - 1], coarse[i], 0, nodes))
                    return null;
            return WriteNativeRetrackedSpline(nodes);
        }

        private bool Advance(TrackNode previous, double t, int depth, List<TrackNode> coarse)
        {
            var h = t - previous.T;
            var guess = new Point2d(previous.Uv.X + h * previous.Slope.X, previous.Uv.Y + h * previous.Slope.Y);
            var reach = .5 * Distance(previous.Point, EdgePoint(t)) + .05;
            if (FindNode(t, guess, reach, out var next))
            {
                coarse.Add(next);
                return true;
            }
            if (depth >= MaxAdvanceDepth)
                return false;
            var midpoint = previous.T + .5 * h;
            return Advance(previous, midpoint, depth + 1, coarse) && Advance(coarse[^1], t, depth + 1, coarse);
        }

        private bool Refine(TrackNode first, TrackNode last, int depth, List<TrackNode> nodes)
        {
            if (Fits(first, last))
            {
                nodes.Add(last);
                return true;
            }
            if (depth >= MaxRefinementDepth || nodes.Count >= MaxNodes)
                return false;
            var t = first.T + .5 * (last.T - first.T);
            var reach = .5 * Distance(first.Point, last.Point) + .05;
            return FindNode(t, Between(first, last, .5), reach, out var middle) &&
                Refine(first, middle, depth + 1, nodes) && Refine(middle, last, depth + 1, nodes);
        }

        private bool Fits(TrackNode first, TrackNode last)
        {
            ReadOnlySpan<double> fractions = [.25, .5, .75];
            foreach (var fraction in fractions)
            {
                var uv = Between(first, last, fraction);
                var t = first.T + fraction * (last.T - first.T);
                var point = EdgePoint(t);
                var gap = Distance(Evaluate(uv), point);
                var nearest = FindNearby(point, uv, out _, out var found) ? found : gap;
                if (gap > Math.Max(Math.Max(nearest, first.Offset), last.Offset) + Fit)
                    return false;
            }
            return true;
        }

        private bool FindNode(double t, Point2d guess, double reach, out TrackNode node)
        {
            node = default;
            var point = EdgePoint(t);
            return FindNearby(point, guess, out var uv, out var off) && off <= OffsetLimit &&
                Distance(Evaluate(uv), Evaluate(guess)) <= reach && MakeNode(t, uv, out node);
        }

        private bool FindNearby(Point3d point, Point2d from, out Point2d uv, out double distance)
        {
            uv = from;
            distance = 0;
            for (var i = 0; i < NewtonSteps; i++)
            {
                var (at, du, dv) = Derivatives(uv);
                if (!TryRate(du, dv, point.OffsetFrom(at), out var step))
                    return false;
                var length = double.Hypot(step.X, step.Y);
                if (!double.IsFinite(length))
                    return false;
                if (length > MaximumStep)
                    step = new(step.X * MaximumStep / length, step.Y * MaximumStep / length);
                var next = new Point2d(uv.X + step.X, uv.Y + step.Y);
                if (periods.X == 0)
                    next = next with { X = _domain.U.Clamp(next.X) };
                if (periods.Y == 0)
                    next = next with { Y = _domain.V.Clamp(next.Y) };
                var moved = double.Hypot(next.X - uv.X, next.Y - uv.Y);
                uv = next;
                if (moved < 1e-12)
                    break;
            }
            distance = Distance(Evaluate(uv), point);
            return double.IsFinite(distance);
        }

        private bool MakeNode(double t, Point2d uv, out TrackNode node)
        {
            node = default;
            var jet = edge.Curve.EvaluateJet(t, SplineKnotSide.Left);
            var (point, du, dv) = Derivatives(uv);
            if (!TryRate(du, dv, jet.FirstDerivative, out var slope))
                return false;
            node = new(t, uv, slope, jet.Position, Distance(point, jet.Position));
            return true;
        }

        private Point3d EdgePoint(double t) => edge.Curve.Evaluate(t, SplineKnotSide.Left);

        private Point3d Evaluate(Point2d uv)
        {
            var p = Fold(uv);
            return surface.Evaluate(p.X, p.Y);
        }

        private (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) Derivatives(Point2d uv)
        {
            var p = Fold(uv);
            return surface.EvaluateWithDerivatives(p.X, p.Y, SplineKnotSide.Left, SplineKnotSide.Left);
        }

        private Point2d Fold(Point2d point) => new(
            FoldAxis(point.X, _domain.U.Min, periods.X), FoldAxis(point.Y, _domain.V.Min, periods.Y));

        private static double FoldAxis(double x, double low, double period) =>
            period > 0 ? low + PeriodicParameterMath.PositiveRemainder(x - low, period) : x;

        private static double StepPeriodShift(double difference, double period) =>
            period > 0 ? Math.Round(difference / period, MidpointRounding.AwayFromZero) * period : 0;

        private static bool TryRate(Vector3d du, Vector3d dv, Vector3d vector, out Vector2d result)
        {
            result = default;
            var a = Dot(du, du);
            var b = Dot(du, dv);
            var c = Dot(dv, dv);
            var det = a * c - b * b;
            if (!(det > 1e-12 * a * c))
                return false;
            var g0 = Dot(du, vector);
            var g1 = Dot(dv, vector);
            result = new((c * g0 - b * g1) / det, (a * g1 - b * g0) / det);
            return double.IsFinite(result.X) && double.IsFinite(result.Y);
        }

        private static Point2d Between(TrackNode first, TrackNode last, double fraction)
        {
            var h = last.T - first.T;
            return new(Hermite(first.Uv.X, last.Uv.X, h * first.Slope.X, h * last.Slope.X, fraction),
                Hermite(first.Uv.Y, last.Uv.Y, h * first.Slope.Y, h * last.Slope.Y, fraction));
        }

        private static double Hermite(double p0, double p1, double m0, double m1, double s)
        {
            var s2 = s * s;
            var s3 = s * s * s;
            return (2 * s3 - 3 * s2 + 1) * p0 + (s3 - 2 * s2 + s) * m0 + (-2 * s3 + 3 * s2) * p1 + (s3 - s2) * m1;
        }

        private static double Distance(Point3d a, Point3d b)
        {
            var d = a.OffsetFrom(b);
            return Math.Sqrt(Dot(d, d));
        }

        private static double Dot(Vector3d a, Vector3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    }
}
