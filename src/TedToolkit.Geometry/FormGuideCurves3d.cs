// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's eval/form_guide_curves.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An exact homogeneous Bernstein span and its interval in the spline form's parameter.</summary>
public readonly record struct FormGuideBezierSpan(ParameterInterval Interval, ImmutableArray<HomogeneousPoint3d> Controls);

/// <summary>Extracts exact positive-weight controls for a spatial guide.</summary>
public static class FormGuideCurves3d
{
    /// <summary>The largest source knot or control array accepted for a spline guide.</summary>
    public const int MaximumControls = 16_384;
    private const int MaximumDegree = 32;
    private const double MinimumNormalWeight = 2.2250738585072014e-308;

    /// <summary>Restricts a line, circle, ellipse, polyline or spline and extracts its ordered Bézier spans.</summary>
    /// <param name="source">The exact source curve.</param>
    /// <param name="interval">The increasing interval in the source's parameter. Circles and ellipses use radians.</param>
    /// <param name="remainingWork">The available work shared among guide queries. Completed work is deducted even on refusal.</param>
    /// <param name="pieces">The exact spans in increasing spline-form parameter order.</param>
    /// <remarks>Conic spans are reported in the common rational quarter-arc parameter. Each control net uses local parameters from zero to one.
    /// An interior break supplies separate spans on its two sides.</remarks>
    public static bool TryExtract(ICurve3d source, ParameterInterval interval, ref int remainingWork,
        out ImmutableArray<FormGuideBezierSpan> pieces)
    {
        ArgumentNullException.ThrowIfNull(source);
        pieces = [];
        try
        {
            switch (source)
            {
                case LineSegment3d line:
                    if (!Spend(ref remainingWork, 128))
                        return false;
                    return TryRestrictSpline(line.ToBSplineCurve(interval), interval, ref remainingWork, out pieces);
                case Circle3d circle:
                    if (!Spend(ref remainingWork, 128))
                        return false;
                    var (circleForm, circleRange) = ConicSplineForm.Create(circle, interval.Min, interval.Max);
                    return TryRestrictSpline(circleForm, circleRange, ref remainingWork, out pieces);
                case Ellipse3d ellipse:
                    if (!Spend(ref remainingWork, 128))
                        return false;
                    var (ellipseForm, ellipseRange) = ConicSplineForm.Create(ellipse, interval.Min, interval.Max);
                    return TryRestrictSpline(ellipseForm, ellipseRange, ref remainingWork, out pieces);
                case Polyline3d polyline:
                    if (polyline.Points.Length > MaximumControls || !Spend(ref remainingWork, polyline.Points.Length * 4))
                        return false;
                    return TryRestrict(polyline.ToBSplineCurve().ToHomogeneousCurve(), interval, ref remainingWork, out pieces);
                case BSplineCurve spline:
                    return TryRestrictSpline(spline, interval, ref remainingWork, out pieces);
                case HomogeneousBSplineCurve spline:
                    return TryRestrictSpline(spline, interval, ref remainingWork, out pieces);
                default:
                    return false;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Reads the exact controls of a clamped spline already split into Bézier spans.</summary>
    /// <param name="degree">The spline degree from one through 32.</param>
    /// <param name="knots">The expanded spline knot vector. Each interior multiplicity must be degree or degree plus one.</param>
    /// <param name="controls">The finite homogeneous controls with positive weights.</param>
    /// <param name="remainingWork">The work available for reading the source and copying the spans.</param>
    /// <param name="pieces">The extracted spline spans in knot order.</param>
    public static bool TryReadBezierSpans(int degree, ReadOnlySpan<double> knots, ReadOnlySpan<HomogeneousPoint3d> controls,
        ref int remainingWork, out ImmutableArray<FormGuideBezierSpan> pieces)
    {
        pieces = [];
        if (degree is < 1 or > MaximumDegree || controls.Length <= degree || controls.Length > MaximumControls ||
            knots.Length != controls.Length + degree + 1 || !Spend(ref remainingWork, controls.Length + knots.Length))
            return false;
        foreach (var control in controls)
            if (!control.Numerator.IsFinite || !(double.IsFinite(control.Weight) && control.Weight > 0))
                return false;
        foreach (var knot in knots)
            if (!double.IsFinite(knot))
                return false;

        var low = knots[degree];
        var high = knots[controls.Length];
        if (!(low < high) || knots[..(degree + 1)].ContainsAnyExcept(low) || knots[controls.Length..].ContainsAnyExcept(high))
            return false;
        var interior = controls.Length;
        for (var i = degree + 1; i < interior;)
        {
            var next = EndOfRun(knots, i, interior);
            if (next - i < degree || next - i > degree + 1 || !(knots[i - 1] < knots[i] && knots[i] < high))
                return false;
            i = next;
        }

        var result = ImmutableArray.CreateBuilder<FormGuideBezierSpan>();
        for (var span = degree; span < controls.Length; span++)
        {
            if (knots[span] == knots[span + 1])
                continue;
            if (!Spend(ref remainingWork, degree + 1))
                return false;
            result.Add(new(new(knots[span], knots[span + 1]), [.. controls.Slice(span - degree, degree + 1)]));
        }
        pieces = result.ToImmutable();
        return !pieces.IsEmpty;
    }

    private static bool TryRestrictSpline(BSplineCurve spline, ParameterInterval interval, ref int remainingWork,
        out ImmutableArray<FormGuideBezierSpan> pieces)
    {
        pieces = [];
        if (!ChargeSource(spline.ControlPoints.Length, spline.Knots.Length, ref remainingWork))
            return false;
        var controls = new HomogeneousPoint3d[spline.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var weight = spline.Weights.IsEmpty ? 1 : spline.Weights[i];
            controls[i] = new(spline.ControlPoints[i].OffsetFrom(default).Scale(weight), weight);
        }
        return TryRestrict(new(spline.Degree, controls, spline.Knots), interval, ref remainingWork, out pieces);
    }

    private static bool TryRestrictSpline(HomogeneousBSplineCurve spline, ParameterInterval interval, ref int remainingWork,
        out ImmutableArray<FormGuideBezierSpan> pieces)
    {
        pieces = [];
        return ChargeSource(spline.ControlPoints.Length, spline.Knots.Length, ref remainingWork) &&
            TryRestrict(spline, interval, ref remainingWork, out pieces);
    }

    private static bool TryRestrict(HomogeneousBSplineCurve source, ParameterInterval interval, ref int remainingWork,
        out ImmutableArray<FormGuideBezierSpan> pieces)
    {
        pieces = [];
        var degree = source.Degree;
        var low = interval.Min;
        var high = interval.Max;
        if (degree is < 1 or > MaximumDegree || !(source.DomainStart <= low && low < high && high <= source.DomainEnd))
            return false;
        foreach (var control in source.ControlPoints)
            if (control.Weight <= MinimumNormalWeight)
                return false;

        var count = source.ControlPoints.Length;
        var startMultiplicity = SplineBasis.ReadKnotMultiplicity(source.Knots, low);
        var endMultiplicity = SplineBasis.ReadKnotMultiplicity(source.Knots, high);
        if (!ChargeInsertions(degree + 1 - startMultiplicity, degree, ref count, ref remainingWork) ||
            !ChargeInsertions(degree + 1 - endMultiplicity, degree, ref count, ref remainingWork))
            return false;
        var trimmed = source.Extract(interval);
        var insertions = new List<double>();
        count = trimmed.ControlPoints.Length;
        var knots = trimmed.Knots;
        for (var i = degree + 1; i < trimmed.ControlPoints.Length;)
        {
            var next = EndOfRun(knots, i, trimmed.ControlPoints.Length);
            var needed = degree - (next - i);
            if (!ChargeInsertions(needed, degree, ref count, ref remainingWork))
                return false;
            for (var copy = 0; copy < needed; copy++)
                insertions.Add(knots[i]);
            i = next;
        }
        var split = trimmed.InsertKnots(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(insertions));
        return TryReadBezierSpans(degree, split.Knots, split.ControlPoints, ref remainingWork, out pieces);
    }

    private static bool ChargeSource(int controlCount, int knotCount, ref int work) =>
        controlCount <= MaximumControls && knotCount <= MaximumControls && Spend(ref work, 4 * controlCount + knotCount);

    private static bool ChargeInsertions(int needed, int degree, ref int controlCount, ref int work)
    {
        for (var i = 0; i < needed; i++)
        {
            if (!Spend(ref work, controlCount * (degree + 1)) || controlCount + degree + 1 >= MaximumControls)
                return false;
            controlCount++;
        }
        return true;
    }

    private static int EndOfRun(ReadOnlySpan<double> knots, int from, int until)
    {
        var next = from + 1;
        while (next < until && knots[next] == knots[from])
            next++;
        return next;
    }

    private static bool Spend(ref int work, int amount)
    {
        if (work < amount)
            return false;
        work -= amount;
        return true;
    }
}
