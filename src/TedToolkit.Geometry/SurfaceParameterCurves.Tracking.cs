// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the local spline trim walk in solidcore-step/src/assembly/tracked.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    internal static bool TryTrackSplineTrim(PeriodicSplineSurface3d surface, SurfaceBoundaryEdge edge,
        Point2d start, Point2d end, double tolerance, [NotNullWhen(true)] out BSplineCurve2d? curve)
    {
        var tracker = new SplineTrimTracker(surface, edge, tolerance);
        try
        {
            curve = tracker.Follow(start, end, backward: false) ?? tracker.Follow(end, start, backward: true);
            return curve is not null;
        }
        catch (ArithmeticException)
        {
            curve = null;
            return false;
        }
    }

    internal const double MaximumFittedSplineTrimOffset = .02;
    private const double FittedSplineTrimInterpolationOffset = .001;

    internal static bool TryReadFittedSplineTrimAnchor(PeriodicSplineSurface3d surface, SurfaceBoundaryEdge edge,
        Bounds2d chart, double parameter, double tolerance, out Point2d anchor)
    {
        try
        {
            return new SplineTrimTracker(surface, edge, tolerance, chart).TryFindSideAnchor(parameter, out anchor);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
        {
            anchor = default;
            return false;
        }
    }

    internal static bool TryFollowFittedSplineTrim(PeriodicSplineSurface3d surface, SurfaceBoundaryEdge edge,
        Bounds2d chart, Point2d start, Point2d? end, bool backward, double tolerance,
        [NotNullWhen(true)] out BSplineCurve2d? result, out double measuredGap)
    {
        result = null;
        measuredGap = 0;
        try
        {
            result = new SplineTrimTracker(surface, edge, tolerance, chart).Follow(start, end, backward, out measuredGap);
            return result is not null;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
        {
            return false;
        }
    }

    private const double DistantSplineTrimGap = .1;

    internal static bool TryOrientDistantSplineTrim(PeriodicSplineSurface3d surface, SurfaceBoundaryEdge edge,
        ICurve2d forward, ICurve2d backward, double tolerance, out bool reverse)
    {
        var first = MeasureTrackedTrimGap(surface, edge, forward);
        var second = MeasureTrackedTrimGap(surface, edge, backward);
        var forwardAnchors = Anchors(first);
        var backwardAnchors = Anchors(second);

        // On a closed edge both orientations can have the same anchors. Prefer the closer lift
        // in that case and retain the authored orientation on a tie.
        reverse = backwardAnchors > forwardAnchors || backwardAnchors == forwardAnchors && second.Worst < first.Worst;
        var (gap, anchorCount) = reverse ? (second.Worst, backwardAnchors) : (first.Worst, forwardAnchors);
        return anchorCount > 0 && gap > DistantSplineTrimGap;

        int Anchors((double Worst, double First, double Last) measured) => double.IsFinite(measured.Worst)
            ? (measured.First <= tolerance ? 1 : 0) + (measured.Last <= tolerance ? 1 : 0)
            : 0;
    }

    internal static bool TryReplaceDistantSplineTrim(PeriodicSplineSurface3d surface, ICurve2d[] existing,
        ReadOnlySpan<SurfaceParameterEdgeUse> uses, int index, double tolerance, [NotNullWhen(true)] out ICurve2d[]? curves)
    {
        curves = null;
        var edge = uses[index].Edge;
        var seed = existing[index];
        var gap = MeasureTrackedTrimGap(surface, edge, seed).Worst;
        if (!(gap > DistantSplineTrimGap))
            return false;

        var before = (index + uses.Length - 1) % uses.Length;
        var after = (index + 1) % uses.Length;
        var start = TrackUseEnd(existing[before], uses[before].Edge.IsReversed, end: true);
        var end = TrackUseEnd(existing[after], uses[after].Edge.IsReversed, end: false);
        if (edge.IsReversed)
            (start, end) = (end, start);

        var tracker = new SplineTrimTracker(surface, edge, tolerance);
        BSplineCurve2d? best = null;
        Consider(backward: false, TrackUseEnd(seed, reversed: false, end: false), end);
        Consider(backward: true, TrackUseEnd(seed, reversed: false, end: true), start);
        var periods = new Vector2d(surface.IsPeriodicU ? surface.DomainU.Length : 0,
            surface.IsPeriodicV ? surface.DomainV.Length : 0);
        return best is not null && TryInstallTrackedTrim(existing, uses, index, best, periods, out curves);

        void Consider(bool backward, Point2d anchor, Point2d neighbor)
        {
            try
            {
                var candidate = tracker.Follow(anchor, neighbor, backward);
                if (candidate is null)
                    return;
                var candidateGap = MeasureTrackedTrimGap(surface, edge, candidate).Worst;
                if (candidateGap < gap)
                {
                    best = candidate;
                    gap = candidateGap;
                }
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
            {
                // The other end may still supply a usable branch.
            }
        }
    }

    private static (double Worst, double First, double Last) MeasureTrackedTrimGap(PeriodicSplineSurface3d surface,
        SurfaceBoundaryEdge edge, ICurve2d trim, int segments = 16)
    {
        var worst = 0d;
        var first = 0d;
        var last = 0d;
        try
        {
            for (var i = 0; i <= segments; i++)
            {
                var t = edge.Interval.Evaluate(i / (double)segments);
                var side = i == segments ? SplineKnotSide.Left : SplineKnotSide.Right;
                var uv = trim.Evaluate(t, side);
                var lift = surface.Evaluate(uv.X, uv.Y);
                var gap = lift.OffsetFrom(edge.Curve.Evaluate(t, side)).Length;
                if (!double.IsFinite(gap))
                    return (double.NaN, 0, 0);
                if (i == 0)
                    first = gap;
                if (i == segments)
                    last = gap;
                worst = Math.Max(worst, gap);
            }
            return (worst, first, last);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
        {
            return (double.NaN, 0, 0);
        }
    }

    internal static bool TryInstallTrackedTrim(ICurve2d[] existing, ReadOnlySpan<SurfaceParameterEdgeUse> uses,
        int index, ICurve2d replacement, Vector2d periods, [NotNullWhen(true)] out ICurve2d[]? curves)
    {
        curves = null;
        var updated = (ICurve2d[])existing.Clone();
        updated[index] = replacement;
        for (var offset = 0; offset < updated.Length - 1; offset++)
        {
            var i = (index + offset) % updated.Length;
            var before = (i + updated.Length - 1) % updated.Length;
            var wanted = TrackUseEnd(updated[before], uses[before].Edge.IsReversed, end: true);
            var start = TrackUseEnd(updated[i], uses[i].Edge.IsReversed, end: false);
            var delta = wanted.OffsetFrom(start);
            var u = TrackTurn(delta.X, periods.X);
            var v = TrackTurn(delta.Y, periods.Y);
            if (offset > 0 && u == 0 && v == 0)
                break;
            if (u != 0)
                updated[i] = Translate(updated[i], 0, u);
            if (v != 0)
                updated[i] = Translate(updated[i], 1, v);
        }
        for (var i = 0; i < updated.Length; i++)
        {
            var before = (i + updated.Length - 1) % updated.Length;
            var reversed = uses[i].Edge.IsReversed;
            var beforeReversed = uses[before].Edge.IsReversed;
            var actual = Gap(updated);
            var original = Gap(existing);
            if (HasTurn(actual.X, periods.X) && !HasTurn(original.X, periods.X) ||
                HasTurn(actual.Y, periods.Y) && !HasTurn(original.Y, periods.Y))
                return false;

            Vector2d Gap(ICurve2d[] choices) => TrackUseEnd(choices[i], reversed, end: false)
                .OffsetFrom(TrackUseEnd(choices[before], beforeReversed, end: true));
        }
        curves = updated;
        return true;

        static bool HasTurn(double gap, double period) => period > 0 && Math.Abs(gap) >= period / 2;

        static double TrackTurn(double gap, double period) => HasTurn(gap, period) ? WholePeriodOffset(gap, period) : 0;
    }

    internal static Point2d TrackUseEnd(ICurve2d curve, bool reversed, bool end) =>
        reversed == end ? curve.Evaluate(curve.DomainStart) : curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);

    private sealed class SplineTrimTracker(PeriodicSplineSurface3d surface, SurfaceBoundaryEdge edge, double tolerance,
        Bounds2d? fittingChart = null)
    {
        private const int InitialPieces = 64;
        private const int MaximumNodes = 1024;
        private const int MaxAdvanceDepth = 8;
        private const int MaxFitDepth = 10;
        private const int ProjectionIterations = 40;
        private const double MaxProjectionStep = .5;
        private const double RelativeEndpointReach = .02;
        private readonly SurfaceBoundaryExtent.ExtentChart _chart = SurfaceBoundaryExtent.ExtentChart.FromSurface(surface);

        internal BSplineCurve2d? Follow(Point2d from, Point2d to, bool backward) => Follow(from, to, backward, out _);

        internal bool TryFindSideAnchor(double t, out Point2d anchor)
        {
            anchor = default;
            if (fittingChart is not { } side || (side.Width == 0) == (side.Height == 0))
                return false;
            var jet = ReadEdge(t);
            var seed = side.Min;
            var best = double.PositiveInfinity;
            const int stations = 256;
            for (var i = 0; i <= stations; i++)
            {
                var fraction = i / (double)stations;
                var candidate = new Point2d(side.U.Evaluate(fraction), side.V.Evaluate(fraction));
                var distance = Evaluate(candidate).OffsetFrom(jet.Position).Length;
                if (distance >= best)
                    continue;
                seed = candidate;
                best = distance;
            }
            if (!ReadNearby(t, jet, seed, best + .05, out var node))
                return false;
            anchor = node.Uv;
            return true;
        }

        internal BSplineCurve2d? Follow(Point2d from, Point2d? to, bool backward, out double measuredGap)
        {
            measuredGap = 0;
            var range = edge.Interval;
            var firstT = backward ? range.Max : range.Min;
            var endT = backward ? range.Min : range.Max;
            if (!(range.Length > 0) || !ReadAnchor(firstT, from, out var first))
                return null;

            var stations = new List<TrackNode>(InitialPieces + 1) { first };
            for (var i = 1; i <= InitialPieces; i++)
            {
                var t = double.Lerp(firstT, endT, i / (double)InitialPieces);
                if (!Advance(stations[^1], t, 0, stations))
                    return null;
            }

            if (to is { } required)
            {
                var predicted = stations[^1].Uv;
                var aligned = fittingChart is null ? _chart.Unwrap(required, predicted) : required;
                if (Math.Abs(aligned.X - predicted.X) > RelativeEndpointReach * surface.DomainU.Length ||
                    Math.Abs(aligned.Y - predicted.Y) > RelativeEndpointReach * surface.DomainV.Length ||
                    !ReadAnchor(endT, aligned, out var end))
                    return null;
                stations[^1] = end;
            }
            if (backward)
                stations.Reverse();

            var nodes = new List<TrackNode>(stations.Count) { stations[0] };
            for (var i = 1; i < stations.Count; i++)
                if (!Refine(stations[i - 1], stations[i], 0, nodes))
                    return null;

            var points = new List<Point2d>(3 * nodes.Count - 2) { nodes[0].Uv };
            var knots = new List<double>(3 * nodes.Count + 2) { range.Min, range.Min, range.Min, range.Min };
            for (var i = 1; i < nodes.Count; i++)
            {
                var a = nodes[i - 1];
                var b = nodes[i];
                var (firstControl, secondControl) = Controls(a, b);
                points.Add(firstControl);
                points.Add(secondControl);
                points.Add(b.Uv);
                knots.AddRange([b.T, b.T, b.T]);
            }
            knots.Add(range.Max);
            if (!points.All(IsFinite))
                return null;
            var result = new BSplineCurve2d(3, points.ToArray(), knots.ToArray());
            if (fittingChart is null)
                return Lifts(surface, _chart, edge.Curve, result, range, tolerance) ? result : null;

            measuredGap = MeasureTrackedTrimGap(surface, edge, result, segments: 512).Worst;
            if (!(measuredGap <= MaximumFittedSplineTrimOffset) ||
                !Lifts(surface, _chart, edge.Curve, result, range, MaximumFittedSplineTrimOffset))
                return null;
            foreach (var node in nodes)
                measuredGap = Math.Max(measuredGap, node.Offset);
            for (var i = 1; i < nodes.Count; i++)
            for (var j = 1; j < 8; j++)
            {
                var t = double.Lerp(nodes[i - 1].T, nodes[i].T, j / 8d);
                var uv = result.Evaluate(t);
                measuredGap = Math.Max(measuredGap, Evaluate(uv).OffsetFrom(ReadEdge(t).Position).Length);
            }
            return measuredGap <= MaximumFittedSplineTrimOffset ? result : null;
        }

        private bool Advance(TrackNode previous, double t, int depth, List<TrackNode> stations)
        {
            if (stations.Count >= MaximumNodes || previous.T == t)
                return false;
            var hint = Clamp(previous.Uv.Along(previous.Slope, t - previous.T));
            var jet = ReadEdge(t);
            var reach = .5 * jet.Position.OffsetFrom(previous.Point).Length + .05;
            if (ReadNearby(t, jet, hint, reach, out var next))
            {
                stations.Add(next);
                return true;
            }
            if (depth >= MaxAdvanceDepth)
                return false;
            var middle = double.Lerp(previous.T, t, .5);
            return Advance(previous, middle, depth + 1, stations) && Advance(stations[^1], t, depth + 1, stations);
        }

        private bool Refine(TrackNode a, TrackNode b, int depth, List<TrackNode> nodes)
        {
            if (nodes.Count >= MaximumNodes)
                return false;
            if (Fits(a, b))
            {
                nodes.Add(b);
                return true;
            }
            var t = double.Lerp(a.T, b.T, .5);
            var reach = .5 * b.Point.OffsetFrom(a.Point).Length + .05;
            return depth < MaxFitDepth && t > a.T && t < b.T &&
                ReadNearby(t, ReadEdge(t), Clamp(FitPoint(a, b, .5)), reach, out var middle) &&
                Refine(a, middle, depth + 1, nodes) && Refine(middle, b, depth + 1, nodes);
        }

        private bool Fits(TrackNode a, TrackNode b)
        {
            for (var i = 1; i < 8; i++)
            {
                var fraction = i / 8d;
                var uv = FitPoint(a, b, fraction);
                if (!IsFinite(uv) || Clamp(uv) != uv)
                    return false;
                var t = double.Lerp(a.T, b.T, fraction);
                var jet = ReadEdge(t);
                var gap = Evaluate(uv).OffsetFrom(jet.Position).Length;
                if (fittingChart is null)
                {
                    if (!(gap <= tolerance))
                        return false;
                    continue;
                }
                if (!(gap <= MaximumFittedSplineTrimOffset) ||
                    gap > Math.Max(a.Offset, b.Offset) + FittedSplineTrimInterpolationOffset &&
                    (!ReadNearby(t, jet, uv, .05, out var nearest) ||
                     gap > nearest.Offset + FittedSplineTrimInterpolationOffset))
                    return false;
            }
            return true;
        }

        private bool ReadAnchor(double t, Point2d uv, out TrackNode node)
        {
            node = default;
            if (!IsFinite(uv) || Clamp(uv) != uv)
                return false;
            var jet = ReadEdge(t);
            var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            return MakeNode(t, jet, uv, point, du, dv, out node);
        }

        private bool ReadNearby(double t, CurveDerivatives3d jet, Point2d hint, double reach, out TrackNode node)
        {
            node = default;
            if (!IsFinite(hint))
                return false;
            var origin = Evaluate(hint);
            var uv = hint;
            for (var i = 0; i < ProjectionIterations; i++)
            {
                var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
                if (point.OffsetFrom(jet.Position).Length <= tolerance / 8)
                    break;
                if (ReadRate(du, dv, jet.Position.OffsetFrom(point)) is not { } step)
                    return false;
                var length = double.Hypot(step.X, step.Y);
                var next = Clamp(uv.Along(step, length > MaxProjectionStep ? MaxProjectionStep / length : 1));
                var move = next.DistanceTo(uv);
                uv = next;
                if (move <= 1e-12)
                    break;
            }
            var (position, u, v) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            if (fittingChart is not null &&
                (Math.Abs(uv.X - hint.X) > .05 * surface.DomainU.Length || Math.Abs(uv.Y - hint.Y) > .05 * surface.DomainV.Length))
                return false;
            return position.OffsetFrom(origin).Length <= reach && MakeNode(t, jet, uv, position, u, v, out node);
        }

        private bool MakeNode(double t, CurveDerivatives3d jet, Point2d uv, Point3d point, Vector3d du, Vector3d dv,
            out TrackNode node)
        {
            node = default;
            var offset = point.OffsetFrom(jet.Position).Length;
            var limit = fittingChart is null ? tolerance : MaximumFittedSplineTrimOffset;
            if (!(offset <= limit) || ReadRate(du, dv, jet.FirstDerivative) is not { } slope)
                return false;
            node = new(t, uv, slope, jet.Position, offset);
            return true;
        }

        private Vector2d? ReadRate(Vector3d du, Vector3d dv, Vector3d spatial)
        {
            if (fittingChart is not { } side || side.Width > 0 && side.Height > 0)
                return SolveUvRate(du, dv, spatial);
            var direction = side.Width == 0 ? dv : du;
            if (!direction.TryGetLengthAndDirection(out var length, out var unit) || !(length > 0 && double.IsFinite(length)))
                return null;
            var component = spatial.Dot(unit) / length;
            if (!double.IsFinite(component))
                return null;
            return side.Width == 0 ? new(0, component) : new(component, 0);
        }

        private CurveDerivatives3d ReadEdge(double t) =>
            edge.Curve.EvaluateJet(t, t == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);

        private Point3d Evaluate(Point2d uv) => surface.Evaluate(uv.X, uv.Y);

        private Point2d Clamp(Point2d uv) => fittingChart is { } chart
            ? new(chart.U.Clamp(uv.X), chart.V.Clamp(uv.Y))
            : new(surface.IsPeriodicU ? uv.X : surface.DomainU.Clamp(uv.X), surface.IsPeriodicV ? uv.Y : surface.DomainV.Clamp(uv.Y));

        private (Point2d First, Point2d Second) Controls(TrackNode a, TrackNode b)
        {
            var third = (b.T - a.T) / 3;
            var first = a.Uv.Along(a.Slope, third);
            var second = b.Uv.Along(b.Slope, -third);
            return fittingChart is null ? (first, second) : (Clamp(first), Clamp(second));
        }

        private Point2d FitPoint(TrackNode a, TrackNode b, double fraction)
        {
            if (fittingChart is null)
                return Hermite(a, b, fraction);
            var (first, second) = Controls(a, b);
            var p = a.Uv.Along(first.OffsetFrom(a.Uv), fraction);
            var q = first.Along(second.OffsetFrom(first), fraction);
            var r = second.Along(b.Uv.OffsetFrom(second), fraction);
            var left = p.Along(q.OffsetFrom(p), fraction);
            var right = q.Along(r.OffsetFrom(q), fraction);
            return left.Along(right.OffsetFrom(left), fraction);
        }

        private static Point2d Hermite(TrackNode a, TrackNode b, double s)
        {
            var square = s * s;
            var cube = square * s;
            var h = b.T - a.T;
            return a.Uv.Along(b.Uv.OffsetFrom(a.Uv), 3 * square - 2 * cube)
                .Along(a.Slope, h * (cube - 2 * square + s))
                .Along(b.Slope, h * (cube - square));
        }
    }

    private readonly record struct TrackNode(double T, Point2d Uv, Vector2d Slope, Point3d Point, double Offset);
}
