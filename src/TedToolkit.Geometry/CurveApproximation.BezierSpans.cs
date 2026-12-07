// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts build_bezier_spans and split_segment in SolidCore's curve/curve_cache.rs.

namespace TedToolkit.Geometry;

public static partial class CurveApproximation
{
    /// <summary>Fits one cubic Bézier span between each pair of consecutive stations using endpoint positions and first derivatives.</summary>
    /// <param name="curve">The curve to sample.</param>
    /// <param name="stations">At least two finite increasing parameters inside the source domain.</param>
    /// <returns>Clamped cubic splines over the supplied parameter intervals in order.</returns>
    /// <remarks>Station endpoints use the one-sided derivatives from inside each span.
    /// This fit interpolates positions and first derivatives at those endpoints.</remarks>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">Stations are out of range, unordered, or separated by a nonfinite width.</exception>
    /// <exception cref="ArithmeticException">An endpoint, derivative, or Bézier handle is not representable.</exception>
    public static BSplineCurve[] CreateCubicBezierSpans(this ICurve3d curve, ReadOnlySpan<double> stations)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (stations.Length < 2 || !(stations[0] >= curve.DomainStart && stations[^1] <= curve.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(stations));
        for (var i = 1; i < stations.Length; i++)
        {
            var width = stations[i] - stations[i - 1];
            if (!(width > 0 && double.IsFinite(width)))
                throw new ArgumentOutOfRangeException(nameof(stations));
        }

        var spans = new BSplineCurve[stations.Length - 1];
        for (var i = 0; i < spans.Length; i++)
            spans[i] = FitBezierSpan(curve, new(stations[i], stations[i + 1]));
        return spans;
    }

    /// <summary>Refines a cubic Bézier approximation using the source position and derivative at its parameter midpoint.</summary>
    /// <param name="curve">The original curve being approximated.</param>
    /// <param name="span">One unweighted clamped cubic Bézier span inside the source domain.</param>
    /// <returns>Two cubic spans that meet at the source midpoint and preserve the input span's outer endpoint data.</returns>
    /// <exception cref="ArgumentNullException">The source or span is null.</exception>
    /// <exception cref="ArgumentException">The supplied spline is outside the source domain or is not an unweighted cubic Bézier span.</exception>
    /// <exception cref="ArithmeticException">The split or the new controls exceed the available precision.</exception>
    public static (BSplineCurve Left, BSplineCurve Right) RefineCubicBezierSpan(this ICurve3d curve, BSplineCurve span)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(span);
        var start = span.DomainStart;
        var end = span.DomainEnd;
        if (span.Degree != 3 || span.ControlPoints.Length != 4 || !span.IsClamped || !span.Weights.IsEmpty ||
            !(curve.DomainStart <= start && end <= curve.DomainEnd))
            throw new ArgumentException("Refinement requires one unweighted cubic Bézier span on the source curve.", nameof(span));

        var middle = double.Lerp(start, end, .5);
        if (!(start < middle && middle < end))
            throw new ArithmeticException("A midpoint cannot be represented inside the Bézier interval.");
        var leftWidth = middle - start;
        var rightWidth = end - middle;
        var joint = Sample(curve, middle, SplineKnotSide.Right);
        var before = joint.Point.Along(joint.Derivative, -leftWidth / 3);
        var after = joint.Point.Along(joint.Derivative, rightWidth / 3);
        if (!before.IsFinite || !after.IsFinite)
            throw new ArithmeticException("A refined Bézier handle exceeds the finite range.");
        var p = span.ControlPoints;
        // The rounded midpoint can split a short parameter interval unevenly.
        var leftHandle = Blend(p[0], p[1], leftWidth / (end - start));
        var rightHandle = Blend(p[3], p[2], rightWidth / (end - start));
        return (Bezier(new(start, middle), p[0], leftHandle, before, joint.Point),
            Bezier(new(middle, end), joint.Point, after, rightHandle, p[3]));

        static Point3d Blend(Point3d from, Point3d to, double fraction) =>
            new(double.Lerp(from.X, to.X, fraction), double.Lerp(from.Y, to.Y, fraction),
                double.Lerp(from.Z, to.Z, fraction));
    }

    internal static BSplineCurve FitBezierSpan(ICurve3d curve, ParameterInterval range)
    {
        var start = Sample(curve, range.Min, SplineKnotSide.Right);
        var end = Sample(curve, range.Max, SplineKnotSide.Left);
        if (!CubicSpan.TryCreate(start, end, out var span))
            throw new ArithmeticException("A Bézier handle exceeds the finite range.");
        return Bezier(range, start.Point, span.FirstHandle, span.SecondHandle, end.Point);
    }

    private static BSplineCurve Bezier(ParameterInterval range, Point3d a, Point3d b, Point3d c, Point3d d) =>
        new(3, [a, b, c, d], [range.Min, range.Min, range.Min, range.Min, range.Max, range.Max, range.Max, range.Max]);
}
