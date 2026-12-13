// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/assembly.rs::{seating_shift,seat_seam_trims,face_domain}
// for a single edge loop on a polynomial tensor spline closed in U.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    // Run after measuring and staging the unseated trims' edge allowances. This
    // operation keeps exactly those allowances, and never chooses a periodic copy.
    internal static LoopRecord SeatStepSplineUSeams(PeriodicSplineSurface3d surface, LoopRecord loop,
        Func<int, double> edgeTolerance, out FaceDomainRecord? modeledDomain)
    {
        modeledDomain = null;
        if (!surface.IsPeriodicU || surface.IsPeriodicV || surface.Spline is not BSplineSurface spline ||
            !spline.Weights.IsEmpty || loop.Trims.IsDefaultOrEmpty || loop.Trims.Any(use => use.ParameterInterval.HasValue) ||
            !(surface.DomainU.Length > 0 && double.IsFinite(surface.DomainU.Length)))
            return loop;

        var lines = new List<(int Position, int Edge, double Line)>();
        var trims = loop.Trims;
        for (var i = 0; i < trims.Length; i++)
        {
            var use = trims[i];
            if (use.Edge is not { } edge ||
                trims.Count(other => other.Edge == edge) != 2 ||
                !TryReadStepSeatingControls(use.ParameterCurve, out var points, out var degree))
                continue;

            var low = surface.DomainU.Min;
            var high = surface.DomainU.Max;
            var u = points[0].X;
            var line = Math.Abs(u - low) <= Math.Abs(u - high) ? low : high;
            if (TryProveStepSeatingShift(surface, points, degree, line, null, edgeTolerance(edge)))
                lines.Add((i, edge, line));
        }

        var changed = false;
        var result = trims.ToBuilder();
        foreach (var (position, edge, line) in lines)
        {
            if (!lines.Any(other => other.Edge == edge && other.Position != position && other.Line != line))
                continue;
            Seat(position, line, null);
            SeatNeighbor((position + trims.Length - 1) % trims.Length, line, atLoopEnd: true);
            SeatNeighbor((position + 1) % trims.Length, line, atLoopEnd: false);
        }
        if (!changed)
            return loop;

        var seated = loop with { Trims = result.MoveToImmutable() };
        modeledDomain = ReadStepSplinePcurveDomain(surface, seated);
        return seated;

        void SeatNeighbor(int position, double line, bool atLoopEnd)
        {
            if (!lines.Any(match => match.Position == position))
                Seat(position, line, atLoopEnd == result[position].IsReversed);
        }

        void Seat(int position, double line, bool? first)
        {
            var use = result[position];
            if (use.Edge is not { } edge ||
                !TryReadStepSeatingControls(use.ParameterCurve, out var points, out var degree))
                return;

            var moved = StepSeatingControls(points.Length, first);
            foreach (var point in points.AsSpan()[moved])
            {
                if (point.X == line)
                    continue;
                // The complete seam proofs were read before any edits. Adjacent
                // endpoint proofs read the current polygon in loop traversal order.
                if (first.HasValue &&
                    !TryProveStepSeatingShift(surface, points, degree, line, first, edgeTolerance(edge)))
                    return;
                result[position] = use with { ParameterCurve = SetStepSeatingU(use.ParameterCurve, moved, line) };
                changed = true;
                return;
            }
        }
    }

    private static bool TryProveStepSeatingShift(PeriodicSplineSurface3d surface, ReadOnlySpan<Coordinate2> points,
        int degree, double line, bool? first, double tolerance)
    {
        const double ulp = 2.2204460492503131e-16;
        const double unit = ulp / 2;
        const double gammaFour = 4 * unit / (1 - 4 * unit);
        const double seamSliver = 1e-3;
        var u = surface.DomainU;
        var across = surface.DomainV;
        var count = Math.Min(degree + 1, points.Length);
        var window = first switch { true => points[..count], false => points[^count..], null => points };
        var moved = points[StepSeatingControls(points.Length, first)];
        var delta = 0d;
        foreach (var point in moved)
            delta = Math.Max(delta, Math.Abs(point.X - line));
        if (!(delta <= seamSliver * u.Length))
            return false;
        delta *= 1 + 4 * ulp;

        double a = line, b = line, v0 = double.PositiveInfinity, v1 = double.NegativeInfinity;
        foreach (var point in window)
        {
            a = Math.Min(a, point.X);
            b = Math.Max(b, point.X);
            v0 = Math.Min(v0, point.Y);
            v1 = Math.Max(v1, point.Y);
        }

        var pad = 8 * ulp * (Math.Abs(u.Min) + Math.Abs(u.Max) + u.Length + Math.Abs(a) + Math.Abs(b));
        var pastV = Math.Max(0, Math.Max(across.Min - v0, v1 - across.Max)) * (1 + unit);
        var acrossRange = new ParameterInterval(across.Clamp(v0), across.Clamp(v1));
        var displacement = 0d;
        if ((b >= u.Min && a <= u.Max && !AddPart(Math.Max(a, u.Min), Math.Min(b, u.Max))) ||
            (a < u.Min && !AddPart(a + u.Length, Math.Min(b, u.Min) + u.Length)) ||
            (b > u.Max && !AddPart(Math.Max(a, u.Max) - u.Length, b - u.Length)))
            return false;
        var outward = displacement * (1 + 4 * ulp);
        return double.IsFinite(outward) && outward <= tolerance;

        bool AddPart(double start, double end)
        {
            if (!(start < end))
                return true;
            var pastU = Math.Max(0, Math.Max(u.Min - (start - pad), (end + pad) - u.Max)) * (1 + unit);
            if (!surface.TryGetPolynomialPartialBound(SurfaceParameterAxis.U, acrossRange, out var partial, pastU, pastV))
                return false;
            displacement += delta * partial * (1 + gammaFour);
            return true;
        }
    }

    private static Range StepSeatingControls(int count, bool? first) =>
        first switch { true => ..1, false => (count - 1).., null => .. };

    private static bool TryReadStepSeatingControls(CurveRecord curve, out Coordinate2[] points, out int degree)
    {
        switch (curve)
        {
            case SplineCurve2dRecord polynomial:
                degree = polynomial.Degree;
                points = polynomial.Controls.ToArray();
                break;
            case HomogeneousSplineCurve2dRecord rational when
                rational.Controls.All(point => point.Weight > 0 && double.IsFinite(point.Weight)):
                degree = rational.Degree;
                points = rational.Controls.Select(point => new Coordinate2(point.Numerator.X / point.Weight,
                    point.Numerator.Y / point.Weight)).ToArray();
                break;
            default:
                degree = 0;
                points = [];
                return false;
        }
        return degree >= 0 && points.Length > degree &&
            points.All(point => double.IsFinite(point.X) && double.IsFinite(point.Y));
    }

    private static CurveRecord SetStepSeatingU(CurveRecord curve, Range moved, double line)
    {
        if (curve is SplineCurve2dRecord polynomial)
        {
            var points = polynomial.Controls.ToBuilder();
            var (start, length) = moved.GetOffsetAndLength(points.Count);
            for (var i = start; i < start + length; i++)
                points[i] = points[i] with { X = line };
            return polynomial with { Controls = points.MoveToImmutable() };
        }

        var rational = (HomogeneousSplineCurve2dRecord)curve;
        var homogeneous = rational.Controls.ToBuilder();
        var (first, count) = moved.GetOffsetAndLength(homogeneous.Count);
        for (var i = first; i < first + count; i++)
        {
            var point = homogeneous[i];
            homogeneous[i] = point with { Numerator = point.Numerator with { X = line * point.Weight } };
        }
        return rational with { Controls = homogeneous.MoveToImmutable() };
    }

    internal static FaceDomainRecord? ReadStepSplinePcurveDomain(PeriodicSplineSurface3d surface, LoopRecord loop)
    {
        var hull = Bounds2d.Empty;
        foreach (var use in loop.Trims)
        {
            if (!TryReadStepSeatingControls(use.ParameterCurve, out var points, out _))
                return null;
            foreach (var point in points)
                hull = hull.Include(new Point2d(point.X, point.Y));
        }

        var u = Padded(hull.U, surface.DomainU);
        var v = Padded(hull.V, surface.DomainV);
        return u.Length > 0 && v.Length > 0 ? new(u.Min, v.Min, u.Max, v.Max) : null;

        static ParameterInterval Padded(ParameterInterval controls, ParameterInterval range)
        {
            const double openDomainSpan = 1e-3;
            var pad = 1e-6 * (1 + controls.Length) + 1e-9 * Math.Max(Math.Abs(controls.Min), Math.Abs(controls.Max));
            var low = Math.Max(range.Min, controls.Min - pad);
            var high = Math.Min(range.Max, controls.Max + pad);
            if (low < high && high - low < openDomainSpan)
            {
                var span = Math.Min(openDomainSpan, range.Length);
                var latest = span < openDomainSpan ? range.Min : range.Max - span;
                low = Math.Clamp(.5 * (low + high) - .5 * span, range.Min, latest);
                high = Math.Min(low + span, range.Max);
            }
            return low <= high ? new(low, high) : ParameterInterval.Empty;
        }
    }
}
