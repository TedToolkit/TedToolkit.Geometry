// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/expansion.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

// Components are ordered from least to most significant. The product guard ensures
// that the residual of the rounded product can be represented exactly as a double.
internal static class FloatingPointExpansion
{
    private static readonly double LeastExactProduct = Math.ScaleB(1, -968);

    internal static double[] Add(ReadOnlySpan<double> first, ReadOnlySpan<double> second) => Combine(first, second, negate: false);

    internal static double[] Subtract(ReadOnlySpan<double> first, ReadOnlySpan<double> second) => Combine(first, second, negate: true);

    internal static (double Sum, double Residual) AddWithResidual(double first, double second)
    {
        var sum = first + second;
        var part = sum - first;
        return (sum, (first - (sum - part)) + (second - part));
    }

    internal static bool TryProduct(double a, double b, [NotNullWhen(true)] out double[]? expansion)
    {
        expansion = null;
        if (!TryReadProduct(a, b, out var rounded, out var residual, out var isZero))
            return false;
        expansion = isZero ? [0] : [residual, rounded];
        return true;
    }

    internal static bool TryScale(ReadOnlySpan<double> expansion, double factor, [NotNullWhen(true)] out double[]? result)
    {
        result = null;
        var terms = new double[checked(2 * expansion.Length)];
        var count = 0;
        if (!TryAccumulateScale(terms, ref count, expansion, factor))
            return false;
        result = count == terms.Length ? terms : terms[..count];
        return true;
    }

    internal static bool TryCross(Vector3d a, Vector3d b, out (double[] X, double[] Y, double[] Z) cross)
    {
        cross = default;
        if (!TryProductDifference(a.Y, b.Z, a.Z, b.Y, out var x) ||
            !TryProductDifference(a.Z, b.X, a.X, b.Z, out var y) ||
            !TryProductDifference(a.X, b.Y, a.Y, b.X, out var z))
            return false;
        cross = (x, y, z);
        return true;
    }

    internal static bool TryDot(Vector3d a, Vector3d b, [NotNullWhen(true)] out double[]? dot)
    {
        dot = null;
        Span<double> terms = stackalloc double[6];
        var count = 0;
        if (!TryAccumulateProduct(terms, ref count, a.X, b.X) ||
            !TryAccumulateProduct(terms, ref count, a.Y, b.Y) ||
            !TryAccumulateProduct(terms, ref count, a.Z, b.Z))
            return false;
        dot = terms[..count].ToArray();
        return true;
    }

    internal static bool TryDeterminant(Vector3d a, Vector3d b, Vector3d c, [NotNullWhen(true)] out double[]? determinant)
    {
        determinant = null;
        if (!TryCross(a, b, out var cross))
            return false;
        // Grow one expansion in X, Y, Z order, using at most two product terms per cross term.
        Span<double> terms = stackalloc double[2 * (cross.X.Length + cross.Y.Length + cross.Z.Length)];
        var count = 0;
        if (!TryAccumulateScale(terms, ref count, cross.X, c.X) ||
            !TryAccumulateScale(terms, ref count, cross.Y, c.Y) ||
            !TryAccumulateScale(terms, ref count, cross.Z, c.Z))
            return false;
        determinant = terms[..count].ToArray();
        return true;
    }

    internal static bool IsZero(ReadOnlySpan<double> expansion)
    {
        foreach (var term in expansion)
            if (term != 0)
                return false;
        return true;
    }

    internal static int Sign(ReadOnlySpan<double> expansion)
    {
        for (var i = expansion.Length - 1; i >= 0; i--)
            if (expansion[i] != 0)
                return expansion[i] > 0 ? 1 : -1;
        return 0;
    }

    internal static double Estimate(ReadOnlySpan<double> expansion)
    {
        var sum = 0d;
        for (var i = expansion.Length - 1; i >= 0; i--)
            sum += expansion[i];
        return sum;
    }

    private static bool TryProductDifference(double a, double b, double c, double d, [NotNullWhen(true)] out double[]? result)
    {
        result = null;
        Span<double> terms = stackalloc double[4];
        var count = 0;
        if (!TryAccumulateProduct(terms, ref count, a, b) || !TryAccumulateProduct(terms, ref count, -c, d))
            return false;
        result = terms[..count].ToArray();
        return true;
    }

    private static bool TryAccumulateScale(Span<double> terms, ref int count, ReadOnlySpan<double> expansion, double factor)
    {
        if (!double.IsFinite(factor))
            return false;
        foreach (var component in expansion)
            if (!TryAccumulateProduct(terms, ref count, component, factor))
                return false;
        return true;
    }

    private static bool TryAccumulateProduct(Span<double> terms, ref int count, double a, double b)
    {
        if (!TryReadProduct(a, b, out var product, out var residual, out _))
            return false;
        count = Grow(terms, count, residual, requireFinite: true);
        if (count < 0)
            return false;
        count = Grow(terms, count, product, requireFinite: true);
        return count >= 0;
    }

    private static bool TryReadProduct(double a, double b, out double product, out double residual, out bool isZero)
    {
        product = residual = 0;
        isZero = a == 0 || b == 0;
        if (isZero)
            return double.IsFinite(a) && double.IsFinite(b);
        product = a * b;
        if (!double.IsNormal(a) || !double.IsNormal(b) || !double.IsFinite(product) || Math.Abs(product) < LeastExactProduct)
            return false;
        residual = Math.FusedMultiplyAdd(a, b, -product);
        return true;
    }

    private static double[] Combine(ReadOnlySpan<double> first, ReadOnlySpan<double> second, bool negate)
    {
        var result = new double[checked(first.Length + second.Length)];
        var count = 0;
        foreach (var component in first)
            if (component != 0)
                result[count++] = component;
        foreach (var component in second)
            count = Grow(result, count, negate ? -component : component, requireFinite: false);
        return count == result.Length ? result : result[..count];
    }

    // Grow-expansion with zero elimination. The checked product paths discard a failed accumulator.
    private static int Grow(Span<double> expansion, int count, double term, bool requireFinite)
    {
        if (term == 0)
            return count;
        var write = 0;
        for (var i = 0; i < count; i++)
        {
            var (sum, residual) = AddWithResidual(term, expansion[i]);
            if (requireFinite && (!double.IsFinite(sum) || !double.IsFinite(residual)))
                return -1;
            if (residual != 0)
                expansion[write++] = residual;
            term = sum;
        }
        if (term != 0)
            expansion[write++] = term;
        return write;
    }
}
