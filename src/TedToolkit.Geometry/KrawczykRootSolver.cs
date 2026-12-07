// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rounded-interval operator and Newton search in solidcore/src/geom/krawczyk.rs.

namespace TedToolkit.Geometry;

internal delegate bool RootLinearization(ReadOnlySpan<double> point, Span<double> values, Span<double> jacobianRows);
internal delegate bool RootEnclosure(ReadOnlySpan<RoundedInterval> region, Span<RoundedInterval> destination);

internal static class KrawczykRootSolver
{
    private const int NewtonSteps = 40;
    private const int InflationSteps = 8;
    private const int StackOrder = 8;

    // Jacobians and preconditioners are row-major. An iterate is only a seed for the interval proof.
    internal static bool TryFindCenter(ReadOnlySpan<double> seed, RootLinearization linearize,
        Span<double> center, Span<double> inverse)
    {
        var n = seed.Length;
        if (n == 0 || center.Length != n || inverse.Length != n * n)
            return false;
        Span<double> values = n <= StackOrder ? stackalloc double[n] : new double[n];
        Span<double> jacobian = n <= StackOrder ? stackalloc double[n * n] : new double[n * n];
        Span<double> next = n <= StackOrder ? stackalloc double[n] : new double[n];
        seed.CopyTo(center);
        var previousStep = double.PositiveInfinity;
        for (var iteration = 0; iteration < NewtonSteps; iteration++)
        {
            if (!TryLinearize(linearize, center, values, jacobian, inverse))
                return false;

            var stepSize = 0d;
            for (var row = 0; row < n; row++)
            {
                var step = 0d;
                for (var column = 0; column < n; column++)
                    step += inverse[row * n + column] * values[column];
                if (!double.IsFinite(step))
                    return false;
                stepSize = Math.Max(stepSize, Math.Abs(step));
                next[row] = center[row] - step;
            }
            if (stepSize == 0 || stepSize >= previousStep)
                return true;
            next.CopyTo(center);
            previousStep = stepSize;
        }
        return TryLinearize(linearize, center, values, jacobian, inverse);
    }

    private static bool TryLinearize(RootLinearization linearize, Span<double> center,
        Span<double> values, Span<double> jacobian, Span<double> inverse)
    {
        foreach (var coordinate in center)
            if (!double.IsFinite(coordinate))
                return false;
        if (!linearize(center, values, jacobian))
            return false;
        var n = center.Length;
        var matrix = new DenseMatrix(n, n, jacobian);
        if (!matrix.TryInvert(out var result))
            return false;
        result.CopyTo(inverse);
        return true;
    }

    // Both outputs are meaningful on success. The enclosure is inside the region of uniqueness.
    internal static bool TryCertify(ReadOnlySpan<double> center, ReadOnlySpan<double> inverse,
        RootEnclosure value, RootEnclosure jacobian, Span<RoundedInterval> enclosure, Span<RoundedInterval> region,
        ReadOnlySpan<ParameterInterval> bounds = default)
    {
        var n = center.Length;
        if (n == 0 || enclosure.Length != n || region.Length != n || inverse.Length != n * n ||
            !bounds.IsEmpty && bounds.Length != n)
            return false;
        Span<RoundedInterval> point = n <= StackOrder ? stackalloc RoundedInterval[n] : new RoundedInterval[n];
        Span<RoundedInterval> values = n <= StackOrder ? stackalloc RoundedInterval[n] : new RoundedInterval[n];
        Span<RoundedInterval> jacobianRows = n <= StackOrder ? stackalloc RoundedInterval[n * n] : new RoundedInterval[n * n];
        Span<RoundedInterval> contraction = n <= StackOrder ? stackalloc RoundedInterval[n * n] : new RoundedInterval[n * n];
        Span<double> radii = n <= StackOrder ? stackalloc double[n] : new double[n];

        for (var i = 0; i < n; i++)
            point[i] = center[i];
        if (!IsFinite(point) || !value(point, values) || !IsFinite(values))
            return false;
        for (var i = 0; i < n; i++)
        {
            RoundedInterval offset = default;
            for (var j = 0; j < n; j++)
                offset += inverse[i * n + j] * values[j];
            var padding = bounds.IsEmpty ? Padding(center[i]) :
                32 * (Math.BitIncrement(1) - 1) * Math.Max(Math.Abs(center[i]), bounds[i].Length);
            radii[i] = Math.BitIncrement(2 * offset.Magnitude + padding);
        }

        for (var iteration = 0; iteration < InflationSteps; iteration++)
        {
            for (var i = 0; i < n; i++)
            {
                region[i] = new(center[i] - radii[i], center[i] + radii[i]);
                if (!bounds.IsEmpty)
                    region[i] = new(Math.Max(region[i].Low, bounds[i].Min), Math.Min(region[i].High, bounds[i].Max));
            }
            if (!IsFinite(region) || !jacobian(region, jacobianRows) || !IsFinite(jacobianRows))
                return false;

            var bound = GetContraction(inverse, jacobianRows, n, contraction);
            ComputeImage(center, inverse, values, contraction, region, enclosure);
            if (!IsFinite(enclosure))
                return false;
            if (IsStrictlyInside(enclosure, region) && (bound < 1 || IsScaledContraction(contraction, radii)))
                return true;
            for (var i = 0; i < n; i++)
            {
                var reach = Math.Max(Math.Abs(enclosure[i].Low - center[i]), Math.Abs(enclosure[i].High - center[i]));
                radii[i] = Math.BitIncrement(1.5 * Math.Max(reach, radii[i]) + (bounds.IsEmpty ? Padding(center[i]) : 0));
            }
        }
        return false;

        static double Padding(double coordinate) => 1e-12 * (1 + Math.Abs(coordinate));
    }

    // The weighted norm can prove uniqueness on a thin box even if the ordinary row sum exceeds one.
    private static bool IsScaledContraction(ReadOnlySpan<RoundedInterval> contraction, ReadOnlySpan<double> radii)
    {
        for (var row = 0; row < radii.Length; row++)
        {
            RoundedInterval magnitude = default;
            for (var column = 0; column < radii.Length; column++)
                magnitude += (RoundedInterval)contraction[row * radii.Length + column].Magnitude * radii[column];
            if (!(magnitude.High < radii[row]))
                return false;
        }
        return true;
    }

    // I - Y F'(X), with an outward-rounded infinity norm for the uniqueness test.
    internal static double GetContraction(ReadOnlySpan<double> inverse, ReadOnlySpan<RoundedInterval> jacobian,
        int order, Span<RoundedInterval> contraction)
    {
        var bound = 0d;
        for (var row = 0; row < order; row++)
        {
            var rowBound = 0d;
            for (var column = 0; column < order; column++)
            {
                RoundedInterval coefficient = row == column ? 1d : 0;
                for (var k = 0; k < order; k++)
                    coefficient -= inverse[row * order + k] * jacobian[k * order + column];
                contraction[row * order + column] = coefficient;
                rowBound = Math.BitIncrement(rowBound + coefficient.Magnitude);
            }
            bound = Math.Max(bound, rowBound);
        }
        return bound;
    }

    // K(X) = x - Y F(x) + (I - Y F'(X))(X - x).
    internal static void ComputeImage(ReadOnlySpan<double> center, ReadOnlySpan<double> inverse,
        ReadOnlySpan<RoundedInterval> values, ReadOnlySpan<RoundedInterval> contraction,
        ReadOnlySpan<RoundedInterval> region, Span<RoundedInterval> image)
    {
        var n = center.Length;
        for (var i = 0; i < n; i++)
        {
            RoundedInterval result = center[i];
            for (var j = 0; j < n; j++)
                result -= inverse[i * n + j] * values[j];
            for (var j = 0; j < n; j++)
                result += contraction[i * n + j] * (region[j] - center[j]);
            image[i] = result;
        }
    }

    internal static bool IsStrictlyInside(ReadOnlySpan<RoundedInterval> enclosure, ReadOnlySpan<RoundedInterval> region)
    {
        for (var i = 0; i < enclosure.Length; i++)
            if (!(enclosure[i].Low > region[i].Low && enclosure[i].High < region[i].High))
                return false;
        return true;
    }

    private static bool IsFinite(ReadOnlySpan<RoundedInterval> values)
    {
        foreach (var interval in values)
            if (!(interval.Low <= interval.High && double.IsFinite(interval.Low) && double.IsFinite(interval.High)))
                return false;
        return true;
    }
}
