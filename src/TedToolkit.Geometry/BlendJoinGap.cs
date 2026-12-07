// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounds in SolidCore's blend/blend_corner/join_gap.rs and blend/blend_corner.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static class BlendJoinGap
{
    private const double Epsilon = 2.2204460492503131e-16;
    internal readonly record struct EdgeBend(double Curvature, double ArcLength);

    internal static double FirstOrderAngle(double reach, double intersectionTolerance, double tangencyAngle)
    {
        if (reach <= 1e-12)
            return tangencyAngle;
        var budget = Budget(intersectionTolerance, reach);
        return budget > 0 ? Math.Min(tangencyAngle, 2 * Math.Atan(.5 * (budget / reach))) : 0;
    }

    internal static double Budget(double intersectionTolerance, double reach) =>
        ((Interval)intersectionTolerance * (1 - 16 * Epsilon) - (Interval)reach * (8 * Epsilon)).Low;

    internal static double? RailCurvature(double curvature, double reach)
    {
        if (!Nonnegative(curvature) || !Nonnegative(reach))
            return null;
        var speed = ((Interval)1).TightSubtract(((Interval)reach).TightMultiply(curvature));
        return speed.Low > 0 ? FiniteUpper(((Interval)curvature).TightDivide(speed)) : null;
    }

    internal static double? Sagitta(double curvature, double x)
    {
        if (!Nonnegative(curvature) || !Nonnegative(x))
            return null;
        var sine = ((Interval)curvature).TightMultiply(x);
        if (sine.High > .5)
            return null;
        var denominator = ((Interval)1).TightAdd(Root(((Interval)1).TightSubtract(sine.Square())));
        return FiniteUpper(sine.TightMultiply(x).TightDivide(denominator));
    }

    internal static double? OverlapGap(double reachA, double shiftA, double reachB, double shiftB,
        Interval cosine, Interval sine, EdgeBend bendA, EdgeBend bendB)
    {
        var a = Around(reachA, shiftA);
        var b = Around(reachB, shiftB);
        if (!a.IsFinite || !b.IsFinite || !cosine.IsFinite || !sine.IsFinite ||
            a.Low <= 0 || b.Low <= 0 || cosine.Low <= 0 || sine.High < 0)
            return null;

        var reach = Math.Max(a.High, b.High);
        var tan = new Interval(Math.Max(0, sine.Low), sine.High).TightDivide(cosine);
        if (!tan.IsFinite || tan.High > .5)
            return null;
        var width = ((Interval)2).TightMultiply(reach).TightMultiply(tan).High;
        var first = BoundSag(bendA, a.High, width);
        var second = BoundSag(bendB, b.High, width);
        if (first is not { } x || second is not { } y)
            return null;
        var largestSag = Math.Max(x, y);
        if (((Interval)largestSag).TightAdd(Math.Max(shiftA, shiftB)).High > reach)
            return null;
        var apart = Math.Max(a.TightSubtract(b.TightDivide(cosine)).Magnitude,
            b.TightSubtract(a.TightDivide(cosine)).Magnitude);
        return FiniteUpper(((Interval)apart).TightAdd(((Interval)largestSag).TightDivide(cosine)));
    }

    private static double? BoundSag(EdgeBend bend, double reach, double width)
    {
        if (!Nonnegative(bend.ArcLength) || RailCurvature(bend.Curvature, reach) is not { } curvature)
            return null;
        var speed = ((Interval)1).TightSubtract(((Interval)reach).TightMultiply(bend.Curvature));
        var required = ((Interval)1.05).TightMultiply(width).TightDivide(speed);
        return required.High <= bend.ArcLength ? Sagitta(curvature, width) : null;
    }

    internal static Interval Around(double value, double radius) => radius == 0 ? value : Interval.Outward(value - radius, value + radius);

    internal static Interval Root(Interval range) => range.IsFinite && range.High >= 0
        ? new(range.Low > 0 ? Math.BitDecrement(Math.Sqrt(range.Low)) : 0,
            range.High > 0 ? Math.BitIncrement(Math.Sqrt(range.High)) : 0)
        : new(double.NegativeInfinity, double.PositiveInfinity);

    internal static Interval UnitDot(Vector3d a, Vector3d b) => Around(a.Dot(b), 32 * Epsilon);
    internal static Interval UnitCrossLength(Vector3d a, Vector3d b) => Around(a.Cross(b).Length, 32 * Epsilon);

    private static double? FiniteUpper(Interval interval) => interval.IsFinite ? interval.High : null;
    private static bool Nonnegative(double value) => double.IsFinite(value) && value >= 0;
}
