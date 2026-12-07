// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rack-tip trochoid and separation certificate in solidcore/src/teeth/involute.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using static TedToolkit.Geometry.ToothCurveBounds;

namespace TedToolkit.Geometry;

internal enum RackFilletBoundary
{
    ToothMidline,
    SpaceMidline,
}

internal readonly record struct RackRootFillet(double PitchRadius, double ToolCenterAlong, double ToolCenterAcross, double ToolRadius,
    int ToothCount, double RootRoll, double JoinRoll)
{
    private const int MaximumSeparationPieces = 4_096;

    internal Point2d Evaluate(double roll)
    {
        var u = PitchRadius * roll - ToolCenterAlong;
        var v = -ToolCenterAcross;
        var length = double.Hypot(u, v);
        var along = ToolCenterAlong - ToolRadius * u / length - PitchRadius * roll;
        var across = ToolCenterAcross - ToolRadius * v / length;
        var (sine, cosine) = Math.SinCos(roll);
        return new((PitchRadius + across) * cosine - along * sine, (PitchRadius + across) * sine + along * cosine);
    }

    internal ToothDerivativeBounds GetDerivativeBounds(double lower, double upper)
    {
        var stretch = new Interval(lower, upper);
        var (_, first, second) = Local(stretch);
        return new(Rotate(stretch, first), Rotate(stretch, second), GetMaximumMagnitude(second));
    }

    internal double GetEvaluationError(double roll, Point2d evaluated)
    {
        var angle = Exact(roll);
        var (point, _, _) = Local(angle);
        return GetDistanceUpperBound(evaluated, Rotate(angle, point));
    }

    internal InvoluteShaftRefusal CheckSeparation()
    {
        var reason = CheckSeparationFrom(RackFilletBoundary.ToothMidline);
        return reason == InvoluteShaftRefusal.None ? CheckSeparationFrom(RackFilletBoundary.SpaceMidline) : reason;
    }

    internal Interval GetSeparationValue(RackFilletBoundary side, double roll)
    {
        var angle = Exact(roll);
        var (point, _, _) = Local(angle);
        return SignedHeight(side, angle, point);
    }

    internal Interval GetSeparationEnclosure(RackFilletBoundary side, double lower, double upper, bool atStart, bool atEnd)
    {
        var (middle, radius) = GetHalfWidth(lower, upper);
        var (value, slope) = GetValueAndSlope(side, middle);
        var stretch = new Interval(lower, upper);
        var (_, _, second) = Local(stretch);
        var curvature = SignedHeight(side, stretch, second);
        var best = GetTaylorAround(value, slope, curvature, radius);
        var width = Math.BitIncrement(upper - lower);
        if (atStart)
        {
            (value, slope) = GetValueAndSlope(side, lower);
            best = HigherLowerEnd(best, GetTaylorFromEnd(value, slope, curvature, width, forward: true));
        }
        if (atEnd)
        {
            (value, slope) = GetValueAndSlope(side, upper);
            best = HigherLowerEnd(best, GetTaylorFromEnd(value, slope, curvature, width, forward: false));
        }
        return best;
    }

    private InvoluteShaftRefusal CheckSeparationFrom(RackFilletBoundary side)
    {
        var refused = side == RackFilletBoundary.ToothMidline ? InvoluteShaftRefusal.CutThrough : InvoluteShaftRefusal.FilletsCross;
        if (!double.IsFinite(RootRoll) || !double.IsFinite(JoinRoll))
            return InvoluteShaftRefusal.SeparationUnproved;
        var lower = Math.Min(RootRoll, JoinRoll);
        var upper = Math.Max(RootRoll, JoinRoll);
        if (lower == upper)
        {
            var at = GetSeparationValue(side, lower);
            if (at.Low > 0)
                return InvoluteShaftRefusal.None;
            return at.High <= 0 ? refused : InvoluteShaftRefusal.SeparationUnproved;
        }

        var pending = new Stack<(double Low, double High)>();
        pending.Push((lower, upper));
        var visited = 0;
        while (pending.TryPop(out var interval))
        {
            if (visited++ >= MaximumSeparationPieces)
                return InvoluteShaftRefusal.SeparationUnproved;
            var (lo, hi) = interval;
            if (GetSeparationEnclosure(side, lo, hi, lo == lower, hi == upper).Low > 0)
                continue;
            var (middle, _) = GetHalfWidth(lo, hi);
            if (GetSeparationValue(side, lo).High <= 0 || GetSeparationValue(side, middle).High <= 0 || GetSeparationValue(side, hi).High <= 0)
                return refused;
            if (!(lo < middle && middle < hi))
                return InvoluteShaftRefusal.SeparationUnproved;
            pending.Push((middle, hi));
            pending.Push((lo, middle));
        }
        return InvoluteShaftRefusal.None;
    }

    private (RoundedVector3d Point, RoundedVector3d First, RoundedVector3d Second) Local(Interval roll)
    {
        var radius = Exact(PitchRadius);
        var across = Exact(ToolCenterAcross);
        var tool = Exact(ToolRadius);
        var w = radius * roll - Exact(ToolCenterAlong);
        var wSquared = Square(w);
        var acrossSquared = Square(across);
        var lengthSquared = wSquared + acrossSquared;
        var length = Sqrt(lengthSquared);
        var stretch = 1 + tool / length;
        var slope = Negate(tool * radius * w / (lengthSquared * length));
        var curvature = Negate(tool * Square(radius) * (acrossSquared - 2 * wSquared) / (lengthSquared * lengthSquared * length));
        var x = radius + across * stretch;
        var y = Negate(w * stretch);
        var dx = across * slope;
        var dy = Negate(radius * stretch + w * slope);
        var d2x = across * curvature;
        var d2y = Negate(2 * radius * slope + w * curvature);
        // The turning frame adds a quarter-turn of the point to the first local derivative.
        return (new(x, y, default), new(dx - y, dy + x, default), new(d2x - 2 * dy - x, d2y + 2 * dx - y, default));
    }

    private (Interval Value, Interval Slope) GetValueAndSlope(RackFilletBoundary side, double roll)
    {
        var angle = Exact(roll);
        var (point, first, _) = Local(angle);
        return (SignedHeight(side, angle, point), SignedHeight(side, angle, first));
    }

    private Interval SignedHeight(RackFilletBoundary side, Interval angle, RoundedVector3d vector) =>
        side == RackFilletBoundary.ToothMidline ? Rotate(angle, vector).Y : Negate(Rotate(angle + Negate(Pi / Exact(ToothCount)), vector).Y);

    private static Interval HigherLowerEnd(Interval current, Interval candidate) =>
        candidate.Low > current.Low || (double.IsNaN(current.Low) && !double.IsNaN(candidate.Low)) ? candidate : current;
}
