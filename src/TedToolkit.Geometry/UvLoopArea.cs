// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the certified signed-area decision in mass/loop_area.rs, using Bézier integrand bounds.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static class UvLoopArea
{
    private const int CellBudget = 4096;
    private const int MaximumDepth = 60;

    // Close gaps with straight segments, matching the directed loop measured by SolidCore.
    internal static bool TryEnclose(ReadOnlySpan<(BSplineCurve Curve, bool Reversed)> curves,
        out Interval area, CancellationToken cancellationToken = default)
    {
        area = default;
        cancellationToken.ThrowIfCancellationRequested();
        var priority = new PriorityQueue<Cell, (double Width, int Order)>();
        var count = 0;
        RoundedVector3d? origin = null;
        RoundedVector3d? previous = null;
        var bounds = default(Interval);
        foreach (var (curve, reversed) in curves)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!CertifiedCurveSegments.TryRead(curve, new(curve.DomainStart, curve.DomainEnd), reversed, 0, out var spans))
                return false;
            foreach (var span in spans)
            {
                var start = span[0].Project();
                origin ??= start;
                if (previous is { } end)
                    bounds += Gap(end - origin.Value, start - origin.Value);
                previous = span[^1].Project();
                for (var i = 0; i < span.Length; i++)
                {
                    var p = span[i];
                    span[i] = p with { X = p.X - origin.Value.X * p.Weight, Y = p.Y - origin.Value.Y * p.Weight };
                }
                var cell = ReadCell(span, 0);
                if (!cell.Area.IsFinite)
                    return false;
                Enqueue(cell);
                bounds += cell.Area;
            }
        }
        // The closing chord ends at the chosen origin and contributes zero in these coordinates.
        if (!bounds.IsFinite)
            return false;

        while (bounds.Low <= 0 && bounds.High >= 0 && count + 2 <= CellBudget && priority.TryDequeue(out var parent, out _))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (firstHalf, secondHalf) = BSplineSurface.BisectControlGrid(parent.Controls, parent.Controls.Length - 1, 0, alongU: true);
            var left = ReadCell(firstHalf, parent.Depth + 1);
            var right = ReadCell(secondHalf, parent.Depth + 1);
            if (!left.Area.IsFinite || !right.Area.IsFinite)
                return false;
            bounds = new(
                ((Interval)bounds.Low - parent.Area.Low + left.Area.Low + right.Area.Low).Low,
                ((Interval)bounds.High - parent.Area.High + left.Area.High + right.Area.High).High);
            Enqueue(left);
            Enqueue(right);
        }
        area = bounds;
        return area.IsFinite;

        void Enqueue(Cell cell)
        {
            if (cell.Depth < MaximumDepth && cell.NeedsRefinement)
                priority.Enqueue(cell, (cell.Area.Low - cell.Area.High, count));
            count++;
        }
    }

    private static Interval Gap(RoundedVector3d a, RoundedVector3d b) => (a.X * b.Y - a.Y * b.X) * .5;

    // Integrate one directed arc without closing it or changing the caller's origin.
    internal static Interval EncloseBezierArc(RoundedSplineControl[] controls, int remainingDepth, bool useCenteredBound = true)
    {
        var cell = ReadCell(controls, 0, useCenteredBound);
        if (remainingDepth == 0 || !cell.NeedsRefinement || !cell.Area.IsFinite ||
            cell.Area.High - cell.Area.Low <= 1e-5 * Math.Max(1, cell.Area.Magnitude))
            return cell.Area;
        var (left, right) = BSplineSurface.BisectControlGrid(controls, controls.Length - 1, 0, alongU: true);
        return EncloseBezierArc(left, remainingDepth - 1, useCenteredBound)
            .TightAdd(EncloseBezierArc(right, remainingDepth - 1, useCenteredBound));
    }

    private static Cell ReadCell(RoundedSplineControl[] controls, int depth, bool useCenteredBound = true)
    {
        var degree = controls.Length - 1;
        if (degree == 0)
            return new(controls, depth, default, false);
        var x = new Interval[controls.Length];
        var y = new Interval[controls.Length];
        var dx = new Interval[degree];
        var dy = new Interval[degree];
        var weight = controls[0].Weight;
        for (var i = 0; i < controls.Length; i++)
        {
            x[i] = controls[i].X;
            y[i] = controls[i].Y;
            weight = weight.Hull(controls[i].Weight);
            if (i == 0)
                continue;
            dx[i - 1] = (x[i] - x[i - 1]) * degree;
            dy[i - 1] = (y[i] - y[i - 1]) * degree;
        }

        // In homogeneous coordinates (x dy - y dx)/2 is (X Y' - Y X')/(2 W²).
        // The Bernstein basis is nonnegative and every basis term integrates to the same value.
        var xy = RoundedBernstein.Product(x, dy);
        var yx = RoundedBernstein.Product(y, dx);
        var denominator = weight.Square();
        var integral = default(Interval);
        for (var i = 0; i < xy.Length; i++)
        {
            xy[i] -= yx[i];
            integral += xy[i].TightDivide(denominator);
        }
        integral = integral.TightDivide(2d * xy.Length);
        var refine = weight.Low != weight.High;
        if (useCenteredBound && refine && denominator.Low > 0 && denominator.IsFinite)
        {
            var center = double.Lerp(denominator.Low, denominator.High, .5);
            var centered = ReadCenteredIntegral(controls, xy, denominator, center);
            if (centered.IsFinite)
            {
                var narrower = new Interval(Math.Max(integral.Low, centered.Low), Math.Min(integral.High, centered.High));
                if (narrower.IsFinite)
                    integral = narrower;
            }
        }
        return new(controls, depth, integral, refine);
    }

    private static Interval ReadCenteredIntegral(RoundedSplineControl[] controls, Interval[] numerator, Interval denominator, double center)
    {
        // For Q = W² and c > 0, use 1/Q = 1/c - (Q-c)/c² + (Q-c)²/(c² Q).
        // Integrate the polynomial terms exactly, then bound the quadratic remainder.
        var weights = Array.ConvertAll(controls, control => control.Weight);
        var difference = RoundedBernstein.Product(weights, weights);
        for (var i = 0; i < difference.Length; i++)
            difference[i] -= center;
        var inverse = ((Interval)1).TightDivide(center);
        var inverseSquared = inverse.Square();
        var residual = ((denominator - center).Square() * inverseSquared).TightDivide(denominator);
        var baseIntegral = default(Interval);
        foreach (var coefficient in numerator)
            baseIntegral += coefficient * (inverse + residual);
        var firstMoment = default(Interval);
        var product = RoundedBernstein.Product(numerator, difference);
        foreach (var coefficient in product)
            firstMoment += coefficient;
        return baseIntegral.TightDivide(2d * numerator.Length) - (firstMoment * inverseSquared).TightDivide(2d * product.Length);
    }

    private readonly record struct Cell(RoundedSplineControl[] Controls, int Depth, Interval Area, bool NeedsRefinement);
}
