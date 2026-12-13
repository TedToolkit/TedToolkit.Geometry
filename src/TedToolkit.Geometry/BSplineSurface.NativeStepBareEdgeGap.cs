// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the bare-edge path through heal/gap.rs and surface/surface/{p5,p7}.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double NativeStepGapParameterZero = 1.2e-8;
    private const double NativeStepGapZero = 1e-12;

    internal bool TryMeasureNativeStepBareEdgeGap(BSplineCurve curve, ParameterInterval interval,
        double intersectionTolerance, double faceZone, bool providerHasRationalNet, out double maximumGap,
        CancellationToken cancellationToken = default)
    {
        maximumGap = 0;
        if (interval.Length <= NativeStepGapParameterZero || !double.IsFinite(interval.Length))
            return false;

        var chart = ActiveSurfaceBounds;
        var sampledMaximum = 0d;
        Point2d? previous = null;
        foreach (var parameter in ReadNativeStepGapStations(curve.Knots, interval))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var target = curve.Evaluate(parameter, SplineKnotSide.Right);
            if (!TryReadNativeStepGapFoot(target, chart, faceZone, providerHasRationalNet, previous, out var foot))
                return false;

            if (previous.HasValue && (!foot.HasValue || foot.Value.Distance > 100 * intersectionTolerance ||
                foot.Value.Distance > intersectionTolerance && chart.IsOnBoundary(foot.Value.Parameters, NativeStepGapZero)) &&
                !TryReadNativeStepGapFoot(target, chart, faceZone, providerHasRationalNet, null, out foot))
                return false;

            // GapFunction records NoDrop as a zero gap with the natural lower UV for the next sample.
            previous = foot?.Parameters ?? chart.Min;
            if (foot is { } found && found.Distance > sampledMaximum)
                sampledMaximum = found.Distance;
        }
        maximumGap = sampledMaximum;
        return true;
    }

    private bool TryReadNativeStepGapFoot(Point3d target, Bounds2d chart, double faceZone,
        bool providerHasRationalNet, Point2d? guess, out SurfacePointDrop? selected)
    {
        selected = null;
        SurfacePointDrop? moved = null;
        if (guess is { } seed && TryDropPointFromSeed(target, seed, out var local,
                SurfacePointDropMode.Closest, faceZone, chart))
        {
            var verdict = CheckNativeStepLocalFoot(target, chart, seed, local);
            if (verdict == NativeStepLocalFoot.Foot)
            {
                selected = local;
                return true;
            }
            if (verdict == NativeStepLocalFoot.Moved)
                moved = local;
        }

        // False means this Minimize adapter has no source-verified route, not native NoDrop.
        if (!TryReadNativeStepMinimizeFeet(target, chart, faceZone, providerHasRationalNet, out var feet))
            return false;

        var best = double.PositiveInfinity;
        foreach (var uv in feet)
        {
            var point = Evaluate(uv.X, uv.Y);
            var gap = point.OffsetFrom(target).Length;
            var score = guess is { } reference ? uv.OffsetFrom(reference).LengthSquared : gap;
            if (score < best)
            {
                best = score;
                selected = new(uv, point, gap, feet.Length > 1);
            }
        }
        if (moved is { } localFoot && (!selected.HasValue || localFoot.Distance < selected.Value.Distance))
            selected = localFoot;
        return true;
    }

    // surface/surface/p7.rs::drop_result_verdict. A moved, non-normal boundary foot enters
    // the global comparison. The orthogonality test can accept a moved normal foot directly.
    private NativeStepLocalFoot CheckNativeStepLocalFoot(Point3d target, Bounds2d chart, Point2d guess,
        SurfacePointDrop local)
    {
        if (local.Distance < NativeStepGapZero)
            return NativeStepLocalFoot.Foot;
        var u = local.Parameters.X;
        var v = local.Parameters.Y;
        if (Math.Abs(u - guess.X) > .5 * chart.Width || Math.Abs(v - guess.Y) > .5 * chart.Height)
            return NativeStepLocalFoot.Refused;

        var (point, du, dv) = EvaluateWithDerivatives(u, v, SplineKnotSide.Left, SplineKnotSide.Left);
        var gap = target.OffsetFrom(point);
        var fu = gap.Dot(UnitOrVertical(du));
        var fv = gap.Dot(UnitOrVertical(dv));
        var tight = NativeStepGapZero * (1 + target.MaximumMagnitude);
        if (Math.Abs(fu) + Math.Abs(fv) < tight)
            return NativeStepLocalFoot.Foot;
        if (Refuses(u, chart.U, fu) || Refuses(v, chart.V, fv))
            return NativeStepLocalFoot.Refused;
        return guess == local.Parameters ? NativeStepLocalFoot.Foot : NativeStepLocalFoot.Moved;

        static Vector3d UnitOrVertical(Vector3d v) => v.TryNormalizeDirection(out var unit) ? unit : new(0, 0, 1);

        bool Refuses(double value, ParameterInterval range, double f)
        {
            if (value < range.Min + NativeStepGapZero)
                return f > NativeStepGapZero;
            if (value > range.Max - NativeStepGapZero)
                return f < -NativeStepGapZero;
            return Math.Abs(f) > tight;
        }
    }

    private enum NativeStepLocalFoot { Refused, Moved, Foot }

    // heal/gap.rs::{sample_knot_range,trimmed_span_values}. The accumulated increments are
    // first normalized in the edge chart. Evaluate that chart again when creating each station.
    private static double[] ReadNativeStepGapStations(ReadOnlySpan<double> expanded, ParameterInterval interval)
    {
        const int requestedCount = 20;
        const int maximumSamples = 1 << 22;
        var knots = new List<double>(expanded.Length);
        foreach (var knot in expanded)
            if (knots.Count == 0 || knots[^1] != knot)
                knots.Add(knot);

        var first = InsertEnd(interval.Min);
        var last = InsertEnd(interval.Max);
        if (first == last)
        {
            knots.RemoveAll(knot => !(interval.Min < knot && knot < interval.Max));
            knots.Insert(0, interval.Min);
            knots.Add(interval.Max);
            first = 0;
            last = knots.Count - 1;
        }

        var spans = last - first;
        var perSpan = Math.Max(2, (requestedCount - 1 + spans - 1) / spans);
        perSpan += perSpan % 2;
        var count = (long)spans * perSpan + 1;
        if (count > maximumSamples)
            throw new ArithmeticException("The native bare-edge gap sample count was exceeded.");

        var stations = new double[(int)count];
        var next = 1;
        stations[0] = interval.Min;
        for (var i = first; i < last; i++)
        {
            var low = i == first ? interval.Min : knots[i];
            var high = i == last - 1 ? interval.Max : knots[i + 1];
            var increment = (high - low) / perSpan;
            var sample = low + increment;
            for (var j = 0; j < perSpan; j++)
            {
                stations[next++] = interval.Evaluate((sample - interval.Min) / interval.Length);
                sample += increment;
            }
        }
        stations[^1] = interval.Max;
        return stations;

        int InsertEnd(double value)
        {
            if (Math.Abs(value - knots[0]) <= NativeStepGapParameterZero)
                return 0;
            if (value < knots[0])
            {
                knots.Insert(0, value);
                return 0;
            }
            if (value > knots[^1])
            {
                knots.Add(value);
                return knots.Count - 1;
            }
            if (Math.Abs(value - knots[^1]) <= NativeStepGapParameterZero)
                return knots.Count - 1;
            for (var i = 1; i < knots.Count; i++)
            {
                if (Math.Abs(value - knots[i]) <= NativeStepGapParameterZero)
                    return i;
                if (value < knots[i])
                {
                    knots.Insert(i, value);
                    return i;
                }
            }
            return 0;
        }
    }
}
