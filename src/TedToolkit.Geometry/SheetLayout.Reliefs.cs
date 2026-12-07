// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts torn ends, corner cuts and bend refusals in solidcore/src/develop.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Reports a torn end whose curve cannot meet the bend-end spline tolerance.</summary>
public sealed class SheetTornEndException : InvalidOperationException
{
    internal SheetTornEndException(int joint, bool atStart)
        : base($"The torn {(atStart ? "start" : "end")} of sheet joint {joint} could not be fitted.")
    {
        Joint = joint;
        AtStart = atStart;
    }

    /// <summary>Gets the index of the bend joint.</summary>
    public int Joint { get; }
    /// <summary>Gets whether the issue is at the start along the joint.</summary>
    public bool AtStart { get; }
}

public static partial class SheetLayout
{
    private const int TearSamples = 64;
    private const int MaximumTearSpans = 16;
    private const double TearTolerance = 1e-3;

    private static ImmutableArray<PlanarProfileSegment> ReadTornEnd(SheetDefinition sheet, SheetConnection.Bend bend, JointFrame frame,
        SheetBendRelief.Tear tear, double from, double to, int joint, bool atStart, CancellationToken cancellationToken)
    {
        var wrap = BendWrap.Create(bend, sheet.Thickness, sheet.KFactor);
        var theta = bend.AngleRadians;
        var normal = tear.Normal;
        if (!(Math.Abs(normal.X) > 1e-9 && wrap.NeutralRadius > 0 && theta > 0))
            return [new ProfileLine(frame.At(from, -wrap.Setback), frame.At(to, theta * wrap.NeutralRadius - wrap.Setback))];

        double Off(double along, double angle, double depth) => wrap.Evaluate(along, angle, depth).OffsetFrom(default).Dot(normal) - tear.Offset;
        double Least(double along, double angle) => Math.Min(Off(along, angle, 0), Off(along, angle, sheet.Thickness));
        var first = Least(from, 0);
        var last = Least(to, theta);
        if (!(double.IsFinite(first) && double.IsFinite(last)))
            throw new SheetTornEndException(joint, atStart);

        var pieces = ImmutableArray.CreateBuilder<PlanarProfileSegment>();
        var previous = 0d;
        for (var i = 1; i < TearSamples; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var lo = theta * (i - .5) / TearSamples;
            var hi = theta * (i + .5) / TearSamples;
            var side = UsesInnerFace(lo);
            if (side == UsesInnerFace(hi))
                continue;
            for (var step = 0; step < 60; step++)
            {
                var middle = (lo + hi) / 2;
                if (UsesInnerFace(middle) == side)
                    lo = middle;
                else
                    hi = middle;
            }
            var next = (lo + hi) / 2;
            AppendRun(previous, next);
            previous = next;
        }
        AppendRun(previous, theta);
        return pieces.ToImmutable();

        (double Outer, double Inner) Need(double angle)
        {
            var clearance = first + (last - first) * angle / theta;
            return (from + (clearance - Off(from, angle, 0)) / normal.X,
                from + (clearance - Off(from, angle, sheet.Thickness)) / normal.X);
        }

        bool UsesInnerFace(double angle)
        {
            var (outer, inner) = Need(angle);
            return normal.X > 0 ? inner > outer : inner < outer;
        }

        Point2d At(double angle)
        {
            var (outer, inner) = Need(angle);
            var along = normal.X > 0 ? Math.Max(outer, inner) : Math.Min(outer, inner);
            return frame.At(along, angle * wrap.NeutralRadius - wrap.Setback);
        }

        void AppendRun(double a, double b)
        {
            if (FitTornRun(At, a, b, cancellationToken) is not { } run)
                throw new SheetTornEndException(joint, atStart);
            pieces.AddRange(run);
        }
    }

    private static ProfileBezier[]? FitTornRun(Func<double, Point2d> at, double start, double end, CancellationToken cancellationToken)
    {
        var step = (end - start) * 1e-5;
        if (!(step > 0))
            return null;
        var firstRate = Rate(start, step);
        var lastRate = Rate(end, -step);
        for (var count = 1; count <= MaximumTearSpans; count++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var h = (end - start) / count;
            var points = new Point2d[count + 1];
            for (var i = 0; i <= count; i++)
                points[i] = at(start + h * i);
            var pieces = ClampedCubics(points, h, firstRate, lastRate);
            if (WithinTolerance(pieces, h))
                return pieces;
        }
        return null;

        Vector2d Rate(double parameter, double h)
        {
            var origin = at(parameter);
            var first = at(parameter + h).OffsetFrom(origin);
            var second = at(parameter + 2 * h).OffsetFrom(origin);
            return (4 * first - second) * (.5 / h);
        }

        bool WithinTolerance(ProfileBezier[] pieces, double h)
        {
            for (var i = 0; i <= TearSamples; i++)
            {
                var x = i / (double)TearSamples * pieces.Length;
                var part = Math.Min((int)x, pieces.Length - 1);
                try
                {
                    if (!(pieces[part].Evaluate(x - part).DistanceTo(at(start + h * x)) <= TearTolerance))
                        return false;
                }
                catch (ArithmeticException)
                {
                    return false;
                }
            }
            return true;
        }
    }

    private static ProfileBezier[] ClampedCubics(Point2d[] points, double step, Vector2d start, Vector2d end)
    {
        var rates = ClampedRates(points, step, start, end);
        var pieces = new ProfileBezier[points.Length - 1];
        for (var i = 0; i < pieces.Length; i++)
            pieces[i] = new([points[i], points[i].Along(rates[i], step / 3),
                points[i + 1].Along(rates[i + 1], -step / 3), points[i + 1]]);
        return pieces;
    }

    private static Vector2d[] ClampedRates(Point2d[] points, double step, Vector2d start, Vector2d end)
    {
        var n = points.Length - 1;
        var rates = new Vector2d[n + 1];
        rates[0] = start;
        rates[n] = end;
        if (n == 1)
            return rates;
        Span<double> diagonal = n <= MaximumTearSpans ? stackalloc double[n] : new double[n];
        diagonal.Fill(4);
        Span<Vector2d> rhs = n <= MaximumTearSpans ? stackalloc Vector2d[n] : new Vector2d[n];
        for (var i = 1; i < n; i++)
            rhs[i] = points[i + 1].OffsetFrom(points[i - 1]) * (3 / step);
        rhs[1] -= start;
        rhs[n - 1] -= end;
        for (var i = 2; i < n; i++)
        {
            var factor = 1 / diagonal[i - 1];
            diagonal[i] -= factor;
            rhs[i] -= rhs[i - 1] * factor;
        }
        for (var i = n - 1; i > 0; i--)
            rates[i] = (rhs[i] - (i + 1 < n ? rates[i + 1] : default)) * (1 / diagonal[i]);
        return rates;
    }

    private static PlanarProfileRegion? ReadCornerCut(SheetCornerRelief corner, DevelopedSheetBend first, DevelopedSheetBend second)
    {
        var r = corner.Size / 2;
        if (!(r > 0 && double.IsFinite(r)) || corner.Kind is SheetCornerReliefKind.Notch or SheetCornerReliefKind.Tear)
            return null;
        var p = Midpoint(first.Near.Start, first.Far.Start);
        var q = Midpoint(second.Near.Start, second.Far.Start);
        if (!RigidTransform2d.TryNormalize(Midpoint(first.Near.End, first.Far.End).OffsetFrom(p), out var u) ||
            !RigidTransform2d.TryNormalize(Midpoint(second.Near.End, second.Far.End).OffsetFrom(q), out var w))
            return null;
        var cross = u.Cross(w);
        if (!(Math.Abs(cross) > 1e-9))
            return null;
        var center = p.Along(u, q.OffsetFrom(p).Cross(w) / cross);
        if (corner.Kind == SheetCornerReliefKind.Square)
        {
            var k = r / Math.Abs(cross);
            return Quadrilateral(center.Along(u + w, k), center.Along(w - u, k),
                center.Along(u + w, -k), center.Along(u - w, k));
        }
        if (corner.Kind != SheetCornerReliefKind.Round)
            return null;

        var (a, b) = ReadCornerGap(first, second, center, r) is { } gap
            ? (gap.Min + gap.Length / 4, gap.Max - gap.Length / 4)
            : (0, Math.PI);
        return CreateCut([new ProfileArc(center, r, a, b - a), new ProfileArc(center, r, b, Math.Tau - (b - a))]);
    }

    private static ParameterInterval? ReadCornerGap(DevelopedSheetBend first, DevelopedSheetBend second, Point2d center, double radius)
    {
        var shared = first.FirstPanel == second.FirstPanel || first.FirstPanel == second.SecondPanel ? first.FirstPanel : first.SecondPanel;
        if (shared != second.FirstPanel && shared != second.SecondPanel)
            return null;
        if (Past(first) is not { } a || Past(second) is not { } b)
            return null;
        var angle = (b.Angle - a.Angle + Math.PI) % Math.Tau;
        if (angle < 0)
            angle += Math.Tau;
        var adjusted = a.Angle + angle - Math.PI;
        var lower = Math.Max(a.Angle - a.Half, adjusted - b.Half);
        var upper = Math.Min(a.Angle + a.Half, adjusted + b.Half);
        return upper > lower ? new(lower, upper) : null;

        (double Angle, double Half)? Past(DevelopedSheetBend zone)
        {
            var near = Midpoint(zone.Near.Start, zone.Near.End);
            var far = Midpoint(zone.Far.Start, zone.Far.End);
            var way = zone.FirstPanel == shared ? far.OffsetFrom(near) : near.OffsetFrom(far);
            if (!RigidTransform2d.TryNormalize(way, out var direction))
                return null;
            var distance = far.OffsetFrom(center).Dot(direction);
            return distance < radius ? (Math.Atan2(direction.Y, direction.X), Math.Acos(Math.Max(-1, distance / radius))) : null;
        }
    }

    private static Point2d Midpoint(Point2d a, Point2d b) => new(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5));
}
