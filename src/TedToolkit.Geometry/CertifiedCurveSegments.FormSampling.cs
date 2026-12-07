// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_curves/sampling.rs using the shared rounded spline arithmetic.

namespace TedToolkit.Geometry;

internal static partial class CertifiedCurveSegments
{
    private const int MaximumFormSamplingPoints = 32_768;
    private const int MaximumFormSamplingWork = 8_000_000;
    private const int MaximumFormSamplingDepth = 20;

    internal static bool TrySampleFormCurve(HomogeneousBSplineCurve curve, double first, double last, double tolerance,
        int limit, out CurveSample3d[] samples)
    {
        samples = [];
        var degree = curve.Degree;
        var reversed = first > last;
        var (start, end) = reversed ? (last, first) : (first, last);
        if (degree is < 1 or > 16 || curve.ControlPoints.Length > MaximumFormSamplingPoints ||
            limit is < 2 or > MaximumFormSamplingPoints || !(tolerance > 0 && double.IsFinite(tolerance)) ||
            !(curve.DomainStart <= start && start < end && end <= curve.DomainEnd && double.IsFinite(end - start)))
            return false;
        var knots = curve.Knots;
        var multiplicity = 1;
        for (var i = 1; i < knots.Length; i++)
        {
            multiplicity = knots[i] == knots[i - 1] ? multiplicity + 1 : 1;
            if (multiplicity > degree && start < knots[i] && knots[i] < end)
                return false;
        }
        var source = new RoundedSplineControl[curve.ControlPoints.Length];
        for (var i = 0; i < source.Length; i++)
        {
            var h = curve.ControlPoints[i];
            if (!(h.Weight > 0))
                return false;
            source[i] = new(h.Numerator.X, h.Numerator.Y, h.Numerator.Z, h.Weight);
        }
        var points = new List<CurveSample3d>(Math.Min(32, limit));
        var work = MaximumFormSamplingWork;
        var toleranceSquared = ((RoundedInterval)tolerance).Square().Low;
        Span<double> arguments = stackalloc double[degree];
        Span<RoundedSplineControl> buffer = stackalloc RoundedSplineControl[degree + 1];
        Span<double> baseline = stackalloc double[7];
        for (var i = 0; i < baseline.Length; i++)
            baseline[i] = start + (end - start) * ((i + 1) / 8d);
        var nextStation = 0;
        var extractionCost = (degree + 1) * (degree + 1) * (degree + 1);
        for (var span = degree; span < source.Length && knots[span] < end; span++)
        {
            var lo = Math.Max(start, knots[span]);
            var hi = Math.Min(end, knots[span + 1]);
            if (lo >= hi)
                continue;
            while (nextStation < baseline.Length && baseline[nextStation] <= lo)
                nextStation++;
            while (nextStation < baseline.Length && baseline[nextStation] < hi)
            {
                var next = baseline[nextStation++];
                if (next > lo && !AppendFormChordSpan(source, knots, span, lo, next, arguments, buffer, extractionCost,
                    toleranceSquared, limit, ref work, points))
                    return false;
                lo = next;
            }
            if (!AppendFormChordSpan(source, knots, span, lo, hi, arguments, buffer, extractionCost,
                    toleranceSquared, limit, ref work, points))
                return false;
        }
        if (points.Count < 2)
            return false;
        if (reversed)
            points.Reverse();
        samples = points.ToArray();
        return true;
    }

    private static bool AppendFormChordSpan(RoundedSplineControl[] source, ReadOnlySpan<double> knots, int span, double lo, double hi,
        Span<double> arguments, Span<RoundedSplineControl> buffer, int extractionCost, double toleranceSquared, int limit,
        ref int work, List<CurveSample3d> output)
    {
        if (work < extractionCost)
            return false;
        work -= extractionCost;
        var controls = ExtractSpan(source, knots, span, lo, hi, arguments, buffer);
        if (!TryReadFormStation(controls[0], out var begin))
            return false;
        if (output.Count == 0)
            output.Add(new(lo, begin));
        var pending = new Stack<FormChordSpan>();
        pending.Push(new(controls, lo, hi, 0));
        while (pending.TryPop(out var piece))
        {
            if (work < piece.Controls.Length || !TryReadFormStation(piece.Controls[^1], out var end))
                return false;
            work -= piece.Controls.Length;
            var a = output[^1].Point;
            if (CertifiesFormChord(piece.Controls, a, end, toleranceSquared))
            {
                if (output.Count == limit)
                    return false;
                output.Add(new(piece.End, end));
                continue;
            }
            var splitCost = 8 * piece.Controls.Length * piece.Controls.Length;
            var middle = piece.Start * .5 + piece.End * .5;
            if (piece.Depth == MaximumFormSamplingDepth || output.Count + pending.Count + 2 > limit ||
                !(piece.Start < middle && middle < piece.End) || work < splitCost)
                return false;
            work -= splitCost;
            var (first, second) = BSplineSurface.BisectControlGrid(piece.Controls, piece.Controls.Length - 1, 0, alongU: true);
            pending.Push(new(second, middle, piece.End, piece.Depth + 1));
            pending.Push(new(first, piece.Start, middle, piece.Depth + 1));
        }
        return true;
    }

    private static bool CertifiesFormChord(ReadOnlySpan<RoundedSplineControl> controls, Point3d a, Point3d b, double toleranceSquared)
    {
        var direction = b.OffsetFrom(a);
        var lengthSquared = direction.LengthSquared;
        var begin = new RoundedVector3d(a);
        var chord = new RoundedVector3d(b) - begin;
        foreach (var control in controls)
        {
            if (control.Weight.Low <= 0)
                return false;
            var region = control.Project();
            if (!region.IsFinite)
                return false;
            var approximate = FormStationMidpoint(region);
            var fraction = lengthSquared > 0 ? Math.Clamp(approximate.OffsetFrom(a).Dot(direction) / lengthSquared, 0, 1) : 0;
            if (!double.IsFinite(fraction))
                return false;
            var delta = region - (begin + chord * fraction);
            if (!(delta.LengthSquared().High <= toleranceSquared))
                return false;
        }
        return true;
    }

    private static bool TryReadFormStation(RoundedSplineControl control, out Point3d station)
    {
        station = default;
        if (!(control.Weight.Low > 0))
            return false;
        var region = control.Project();
        if (!region.IsFinite)
            return false;
        station = FormStationMidpoint(region);
        return true;
    }

    private static Point3d FormStationMidpoint(RoundedVector3d region) =>
        new(region.X.Low * .5 + region.X.High * .5, region.Y.Low * .5 + region.Y.High * .5, region.Z.Low * .5 + region.Z.High * .5);

    private readonly record struct FormChordSpan(RoundedSplineControl[] Controls, double Start, double End, int Depth);
}
