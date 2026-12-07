// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts exact Bernstein composition in SolidCore's geom/form_fill/rechart.rs.

namespace TedToolkit.Geometry;

public static partial class FormFill
{
    /// <summary>Gets the source parameters of three specified corners of a rectangle, in the supplied order.</summary>
    /// <exception cref="ArgumentException">The domain or a corner identity is invalid.</exception>
    public static (Point2d A, Point2d B, Point2d C) GetTriangleParameters(Bounds2d domain,
        SurfaceCorners a, SurfaceCorners b, SurfaceCorners c)
    {
        var min = domain.Min;
        var max = domain.Max;
        var width = max.X - min.X;
        var height = max.Y - min.Y;
        if (!(width > 0 && height > 0 && double.IsFinite(width) && double.IsFinite(height)))
            throw new ArgumentException("The triangle requires a positive finite parameter rectangle.", nameof(domain));

        return (Map(UnitCorner(a)), Map(UnitCorner(b)), Map(UnitCorner(c)));

        Point2d Map(Point2d p) => new(min.X + width * p.X, min.Y + height * p.Y);
    }

    /// <summary>Composes one positive-weight Bézier patch with an oriented Duffy triangle map.</summary>
    /// <param name="surface">A single clamped tensor Bézier patch with positive degrees whose sum is at most sixteen.</param>
    /// <param name="pole">The source corner that becomes the collapsed side at U = 0.</param>
    /// <param name="endAtMinimumV">The source corner reached at U = 1, V = 0.</param>
    /// <param name="endAtMaximumV">The source corner reached at U = 1, V = 1.</param>
    /// <returns>The exactly composed homogeneous patch on the unit square.</returns>
    /// <exception cref="ArgumentException">The source is incompatible or the corners fail to follow the source orientation.</exception>
    /// <exception cref="ArithmeticException">A composed homogeneous control is outside the finite positive-weight range.</exception>
    public static HomogeneousBSplineSurface CreateDuffyTriangle(HomogeneousBSplineSurface surface,
        SurfaceCorners pole, SurfaceCorners endAtMinimumV, SurfaceCorners endAtMaximumV)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var p = surface.DegreeU;
        var q = surface.DegreeV;
        if (p < 1 || q < 1 || (long)p + q > SplineSpace.MaximumDegree || !IsBezier(surface.KnotsU, p) ||
            !IsBezier(surface.KnotsV, q))
            throw new ArgumentException("The triangle requires one clamped Bézier span per axis with total degree at most sixteen.", nameof(surface));
        foreach (var control in surface.ControlPoints)
            if (!(control.Weight > 0))
                throw new ArgumentException("The triangle requires positive control weights.", nameof(surface));

        var a = UnitCorner(pole);
        var b = UnitCorner(endAtMinimumV);
        var c = UnitCorner(endAtMaximumV);
        if ((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X) <= 0)
            throw new ArgumentException("The triangle corners must follow the source orientation.");

        var degree = p + q;
        var width = degree + 1;
        var output = new HomogeneousPoint3d[width * width];
        ReadOnlySpan<double> u = [a.X, b.X, a.X, c.X];
        ReadOnlySpan<double> v = [a.Y, b.Y, a.Y, c.Y];
        Span<double> coefficients = stackalloc double[output.Length];
        Span<double> product = stackalloc double[output.Length];
        for (var j = 0; j <= q; j++)
        for (var i = 0; i <= p; i++)
        {
            coefficients[0] = 1;
            for (var k = 0; k < degree; k++)
            {
                var factor = k < p ? u : v;
                var complement = k < p ? k >= i : k - p >= j;
                MultiplyBilinear(coefficients, product, k, factor, complement);
                var swap = coefficients;
                coefficients = product;
                product = swap;
            }
            var input = surface.ControlPoints[i * (q + 1) + j];
            var binomial = (double)RoundedBernstein.Binomial(p, i) * RoundedBernstein.Binomial(q, j);
            var weighted = new HomogeneousPoint3d(input.Numerator.Scale(binomial), input.Weight * binomial);
            for (var t = 0; t < width; t++)
            for (var r = 0; r < width; r++)
            {
                ref var value = ref output[r * width + t];
                value = SplineSpace.AddScaled(value, weighted, coefficients[t * width + r]);
            }
        }

        // Set every control on the collapsed side from the same original coefficient.
        var poleIndex = (a.X == 0 ? 0 : p) * (q + 1) + (a.Y == 0 ? 0 : q);
        output.AsSpan(0, width).Fill(surface.ControlPoints[poleIndex]);
        foreach (var control in output)
            if (!(control.Weight > 0 && double.IsFinite(control.Weight) && control.Numerator.IsFinite))
                throw new ArithmeticException("The composed triangle needs finite homogeneous controls and positive weights.");

        var unit = SplineSpace.Polynomial(degree, 0, 1);
        return new(degree, degree, output, unit.Knots, unit.Knots);
    }

    private static Point2d UnitCorner(SurfaceCorners corner) => corner switch
    {
        SurfaceCorners.MinimumUMinimumV => new(0, 0),
        SurfaceCorners.MaximumUMinimumV => new(1, 0),
        SurfaceCorners.MaximumUMaximumV => new(1, 1),
        SurfaceCorners.MinimumUMaximumV => new(0, 1),
        _ => throw new ArgumentOutOfRangeException(nameof(corner), "Provide one parameter corner."),
    };

    private static bool IsBezier(ReadOnlySpan<double> knots, int degree)
    {
        var width = degree + 1;
        if (knots.Length != 2 * width || !(knots[0] < knots[^1]))
            return false;
        for (var i = 0; i < width; i++)
            if (knots[i] != knots[0] || knots[width + i] != knots[^1])
                return false;
        return true;
    }

    private static void MultiplyBilinear(ReadOnlySpan<double> input, Span<double> output, int degree,
        ReadOnlySpan<double> factor, bool complement)
    {
        var width = degree + 1;
        var next = width + 1;
        output[..(next * next)].Clear();
        for (var j = 0; j < width; j++)
        for (var i = 0; i < width; i++)
        {
            var value = input[j * width + i];
            for (var b = 0; b < 2; b++)
            for (var a = 0; a < 2; a++)
            {
                var alongR = (double)(a == 0 ? width - i : i + 1) / width;
                var alongT = (double)(b == 0 ? width - j : j + 1) / width;
                var f = factor[b * 2 + a];
                output[(j + b) * next + i + a] += value * (complement ? 1 - f : f) * alongR * alongT;
            }
        }
    }
}
