// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve sampling and circular chord certificates in solidcore/src/teeth/outline.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.ToothCurveBounds;

namespace TedToolkit.Geometry;

internal static class ToothCurveSampling
{
    internal const int MaximumCurvePoints = 50_000;

    internal static ImmutableArray<Point2d> Sample(Func<double, Point2d> evaluate, Func<double, Point2d, double> evaluationError,
        Func<double, double, ToothDerivativeBounds> bounds, double from, double to, double tolerance)
    {
        const int initialPieces = 8;
        var first = Place(from);
        var last = Place(to);
        CheckEndpoint(first);
        CheckEndpoint(last);

        var points = ImmutableArray.CreateBuilder<Point2d>();
        points.Add(first.Point);
        var pending = new Stack<(SamplePoint Start, SamplePoint End)>(initialPieces);
        var end = last;
        for (var i = initialPieces - 1; i >= 0; i--)
        {
            var start = i == 0 ? first : Place(from + (to - from) * i / initialPieces);
            pending.Push((start, end));
            end = start;
        }

        while (pending.TryPop(out var work))
        {
            var (left, right) = work;
            var lower = Math.Min(left.Parameter, right.Parameter);
            var upper = Math.Max(left.Parameter, right.Parameter);
            var middle = Place(0.5 * (left.Parameter + right.Parameter));
            var quarter = evaluate(0.75 * left.Parameter + 0.25 * right.Parameter);
            var threeQuarters = evaluate(0.25 * left.Parameter + 0.75 * right.Parameter);
            var probe = Math.Max(DistanceToChord(quarter, left.Point, right.Point),
                Math.Max(DistanceToChord(middle.Point, left.Point, right.Point), DistanceToChord(threeQuarters, left.Point, right.Point)));
            if (double.IsNaN(probe))
                throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
            var canSplit = lower < middle.Parameter && middle.Parameter < upper;
            if (!(probe > tolerance && canSplit))
            {
                var acceleration = bounds(lower, upper);
                var proved = GetChordError(Math.BitIncrement(upper - lower), left.Point, right.Point,
                    Math.Max(left.Error, right.Error), acceleration);
                if (proved <= tolerance)
                {
                    points.Add(right.Point);
                    continue;
                }
                if (!canSplit)
                    throw new ToothOutlineException(ToothOutlineRefusal.ChordUnproved, tolerance, proved);
            }
            if (points.Count + pending.Count >= MaximumCurvePoints)
                throw new ToothOutlineException(ToothOutlineRefusal.CurveTooFine);
            pending.Push((middle, right));
            pending.Push((left, middle));
        }
        return points.ToImmutable();

        SamplePoint Place(double parameter)
        {
            var point = evaluate(parameter);
            return new(parameter, point, evaluationError(parameter, point));
        }

        void CheckEndpoint(SamplePoint endpoint)
        {
            if (!endpoint.Point.IsFinite)
                throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
            if (!(endpoint.Error < tolerance))
                throw new ToothOutlineException(ToothOutlineRefusal.ChordUnproved, tolerance, endpoint.Error);
        }
    }

    internal static void AppendArc(ImmutableArray<Point2d>.Builder points, ToothOutlinePiece.Arc arc, double tolerance)
    {
        var steps = GetArcSteps(arc, tolerance);
        if (steps > MaximumCurvePoints)
            throw new ToothOutlineException(ToothOutlineRefusal.CurveTooFine);
        var allowance = GetArcPointAllowance(arc);
        for (var i = 0; i < steps; i++)
        {
            var angle = arc.StartAngle + arc.Sweep * i / steps;
            var point = PointOnCircle(arc.Center, arc.Radius, angle);
            var (sine, cosine) = GetSinCos(angle);
            var radius = Exact(arc.Radius);
            var box = new RoundedVector3d(Exact(arc.Center.X) + radius * cosine, Exact(arc.Center.Y) + radius * sine, default);
            var error = GetDistanceUpperBound(point, box);
            if (!(error <= allowance))
                throw new ToothOutlineException(ToothOutlineRefusal.ChordUnproved, tolerance, error);
            points.Add(point);
        }
    }

    internal static Point2d PointOnCircle(Point2d center, double radius, double angle)
    {
        var (sine, cosine) = Math.SinCos(angle);
        return new(center.X + radius * cosine, center.Y + radius * sine);
    }

    internal static double Distance(Point2d a, Point2d b) => double.Hypot(a.X - b.X, a.Y - b.Y);

    internal static double DistanceToChord(Point2d point, Point2d start, Point2d end)
    {
        var chord = end.OffsetFrom(start);
        var length = chord.LengthSquared;
        return length > 0 ? Distance(point, start.Along(chord, Math.Clamp(point.OffsetFrom(start).Dot(chord) / length, 0, 1)))
            : Distance(point, start);
    }

    private static int GetArcSteps(ToothOutlinePiece.Arc arc, double tolerance)
    {
        const int cap = MaximumCurvePoints + 1;
        var radius = arc.Radius;
        var sweep = Math.Abs(arc.Sweep);
        if (!(radius >= 0 && double.IsFinite(radius) && double.IsFinite(arc.StartAngle) && double.IsFinite(sweep)))
            throw new ToothOutlineException(ToothOutlineRefusal.ChordUnproved, tolerance);
        if (radius == 0 || sweep == 0)
            return 1;

        var ratio = Math.Clamp(tolerance / radius, 1e-15, 1);
        var step = 4 * Math.Asin(Math.Sqrt(0.5 * ratio));
        var steps = (int)Math.Clamp(Math.Ceiling(sweep / step), 1, cap);
        var allowance = GetArcPointAllowance(arc);
        if (!(allowance < tolerance))
            throw new ToothOutlineException(ToothOutlineRefusal.ChordUnproved, tolerance, allowance);

        var angleError = (Exact(CertifiedGeometry.Gamma(3)) * (Exact(Math.Abs(arc.StartAngle)) + Exact(sweep))).High;
        var proved = double.PositiveInfinity;
        for (var round = 0; round < 64; round++)
        {
            var widestStep = Exact(sweep) / Exact(steps) + Exact(2 * angleError);
            var (sine, _) = GetSinCos(widestStep * .25);
            proved = (Exact(2 * radius) * Square(sine) + Exact(allowance)).High;
            if (proved <= tolerance || steps >= cap)
                return steps;
            steps = Math.Min(steps + 1 + steps / 16, cap);
        }
        throw new ToothOutlineException(ToothOutlineRefusal.ChordUnproved, tolerance, proved);
    }

    private static double GetArcPointAllowance(ToothOutlinePiece.Arc arc)
    {
        var size = Exact(Math.Abs(arc.Center.X)) + Exact(Math.Abs(arc.Center.Y)) + Exact(2 * arc.Radius);
        var placement = Exact(Math.ScaleB(1, -45)) * Exact(arc.Radius) + Exact(CertifiedGeometry.Gamma(2)) * size;
        return (2 * placement).High;
    }

    private readonly record struct SamplePoint(double Parameter, Point2d Point, double Error);
}
