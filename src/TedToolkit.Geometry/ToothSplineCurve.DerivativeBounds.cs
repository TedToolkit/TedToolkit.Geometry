// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts span_bend, span_rounding and stretch_bend in solidcore/src/teeth/bspline.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class ToothSplineCurve
{
    internal ToothDerivativeBounds GetSpanDerivativeBounds(int span)
    {
        if (span < Degree || span >= _controls.Length)
            return ToothDerivativeBounds.Unknown;
        var start = span - Degree;
        Span<(bool Active, RoundedVector3d Value)> firstControls = stackalloc (bool, RoundedVector3d)[Degree];
        RoundedVector3d? first = null;
        RoundedVector3d? second = null;
        for (var i = 0; i < Degree; i++)
        {
            var j = start + i;
            var low = _knots[j + 1];
            var high = _knots[j + Degree + 1];
            if (low == high)
            {
                firstControls[i] = default;
                continue;
            }
            var derivative = Difference(GetControl(j), GetControl(j + 1), Degree, (Interval)high - low);
            firstControls[i] = (true, derivative);
            first = Include(first, derivative);
        }
        for (var i = 0; i < Degree - 1; i++)
        {
            var j = start + i;
            var low = _knots[j + 2];
            var high = _knots[j + Degree + 1];
            var a = firstControls[i];
            var b = firstControls[i + 1];
            if (low != high && a.Active && b.Active)
                second = Include(second, Difference(a.Value, b.Value, Degree - 1, (Interval)high - low));
        }
        var firstBounds = first ?? ToothDerivativeBounds.UnboundedVector;
        if (Degree == 1)
            return new(firstBounds, default, 0);
        var secondBounds = second ?? ToothDerivativeBounds.UnboundedVector;
        return new(firstBounds, secondBounds, ToothCurveBounds.GetMaximumMagnitude(secondBounds));
    }

    internal double GetSpanEvaluationError(int span)
    {
        if (span < Degree || span >= _controls.Length)
            return double.PositiveInfinity;
        var largest = 0d;
        for (var i = span - Degree; i <= span; i++)
            largest = Math.Max(largest, Math.Max(Math.Abs(_controls[i].X), Math.Abs(_controls[i].Y)));
        return ((Interval)2 * CertifiedGeometry.Gamma(12 * Degree + 4) * largest).High;
    }

    internal ToothDerivativeBounds GetStretchDerivativeBounds(int span, double lower, double upper)
    {
        if (span < Degree || span >= _controls.Length || !(_knots[span] <= lower && lower < upper && upper <= _knots[span + 1]))
            return ToothDerivativeBounds.Unknown;
        var whole = GetSpanDerivativeBounds(span);
        Span<RoundedVector3d> bezier = stackalloc RoundedVector3d[Degree + 1];
        for (var i = 0; i <= Degree; i++)
            bezier[i] = Blossom(span - Degree, lower, upper, i);

        var width = (Interval)upper - lower;
        RoundedVector3d? first = null;
        for (var i = 0; i < Degree; i++)
        {
            bezier[i] = Difference(bezier[i], bezier[i + 1], Degree, width);
            first = Include(first, bezier[i]);
        }
        var firstBounds = Intersect(first.GetValueOrDefault(), whole.First);
        if (Degree == 1)
            return whole with { First = firstBounds };
        RoundedVector3d? second = null;
        var maximum = 0d;
        for (var i = 0; i < Degree - 1; i++)
        {
            var derivative = Difference(bezier[i], bezier[i + 1], Degree - 1, width);
            second = Include(second, derivative);
            maximum = Math.Max(maximum, ToothCurveBounds.GetMaximumMagnitude(derivative));
        }
        return new(firstBounds, Intersect(second.GetValueOrDefault(), whole.Second), Math.Min(maximum, whole.MaximumAcceleration));
    }

    private RoundedVector3d Blossom(int first, double lower, double upper, int upperCount)
    {
        Span<RoundedVector3d> controls = stackalloc RoundedVector3d[Degree + 1];
        for (var i = 0; i <= Degree; i++)
            controls[i] = GetControl(first + i);
        for (var level = 1; level <= Degree; level++)
        {
            Interval argument = level + upperCount <= Degree ? lower : upper;
            for (var i = Degree; i >= level; i--)
            {
                Interval low = _knots[first + i];
                Interval high = _knots[first + i + Degree + 1 - level];
                var share = (argument - low) / (high - low);
                controls[i] = controls[i - 1] + (controls[i] - controls[i - 1]) * share;
            }
        }
        return controls[Degree];
    }

    private RoundedVector3d GetControl(int index) => new(_controls[index].X, _controls[index].Y, default);

    private static RoundedVector3d Difference(RoundedVector3d a, RoundedVector3d b, int factor, Interval width) =>
        new((b.X - a.X) * factor / width, (b.Y - a.Y) * factor / width, default);

    private static RoundedVector3d Include(RoundedVector3d? hull, RoundedVector3d point) =>
        hull is { } value ? new(value.X.Hull(point.X), value.Y.Hull(point.Y), default) : point;

    private static RoundedVector3d Intersect(RoundedVector3d candidate, RoundedVector3d whole) =>
        new(Cut(candidate.X, whole.X), Cut(candidate.Y, whole.Y), default);

    private static Interval Cut(Interval candidate, Interval whole)
    {
        var low = Math.Max(candidate.Low, whole.Low);
        var high = Math.Min(candidate.High, whole.High);
        return low <= high ? new(low, high) : whole;
    }
}
