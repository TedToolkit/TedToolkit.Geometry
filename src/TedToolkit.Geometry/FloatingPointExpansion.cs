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
        foreach (var component in expansion)
        {
            if (!TryReadProduct(component, factor, out var rounded, out var residual, out var isZero))
                return false;
            if (!isZero)
                Grow(terms, count++, residual);
            Grow(terms, count++, rounded);
        }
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
        if (!TryProduct(a.X, b.X, out var x) || !TryProduct(a.Y, b.Y, out var y) || !TryProduct(a.Z, b.Z, out var z))
            return false;
        dot = Add(Add(x, y), z);
        return true;
    }

    internal static bool TryDeterminant(Vector3d a, Vector3d b, Vector3d c, [NotNullWhen(true)] out double[]? determinant)
    {
        determinant = null;
        if (!TryCross(a, b, out var cross) || !TryScale(cross.X, c.X, out var x) ||
            !TryScale(cross.Y, c.Y, out var y) || !TryScale(cross.Z, c.Z, out var z))
            return false;
        determinant = Add(Add(x, y), z);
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
        if (!TryProduct(a, b, out var first) || !TryProduct(c, d, out var second))
            return false;
        result = Subtract(first, second);
        return true;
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
        first.CopyTo(result);
        var count = first.Length;
        foreach (var component in second)
            Grow(result, count++, negate ? -component : component);
        return result;
    }

    private static void Grow(Span<double> expansion, int count, double term)
    {
        for (var i = 0; i < count; i++)
        {
            var (sum, residual) = AddWithResidual(term, expansion[i]);
            expansion[i] = residual;
            term = sum;
        }
        expansion[count] = term;
    }
}
