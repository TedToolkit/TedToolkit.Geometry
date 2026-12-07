// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the outward-rounded polynomial operations in query/curve_surface_gap/polynomial_pieces.rs.

namespace TedToolkit.Geometry;

internal readonly struct RoundedPolynomial
{
    private readonly RoundedInterval[]? _coefficients;

    private RoundedPolynomial(RoundedInterval[] coefficients) => _coefficients = coefficients;

    private ReadOnlySpan<RoundedInterval> Coefficients => _coefficients;

    internal RoundedInterval Constant => Coefficient(0);
    internal RoundedInterval Linear => Coefficient(1);
    internal bool IsLinear => Coefficients.Length <= 2;

    internal static RoundedPolynomial Affine(RoundedInterval constant, RoundedInterval linear) =>
        linear == default ? FromConstant(constant) : new([constant, linear]);

    internal static RoundedPolynomial Between(double start, double end) => Affine(
        ((RoundedInterval)start).TightMultiply(.5).TightAdd(((RoundedInterval)end).TightMultiply(.5)),
        ((RoundedInterval)end).TightSubtract(start).TightMultiply(.5));

    internal static RoundedPolynomial FromConstant(RoundedInterval value) => value == default ? default : new([value]);

    internal RoundedInterval Enclose(RoundedInterval argument)
    {
        var coefficients = Coefficients;
        var result = default(RoundedInterval);
        for (var i = coefficients.Length - 1; i >= 0; i--)
            result = result.TightMultiply(argument).TightAdd(coefficients[i]);
        return result;
    }

    internal RoundedPolynomial Scale(RoundedInterval factor)
    {
        if (factor == default || Coefficients.IsEmpty)
            return default;
        if (factor == (RoundedInterval)1)
            return this;
        var coefficients = Coefficients.ToArray();
        for (var i = 0; i < coefficients.Length; i++)
            coefficients[i] = coefficients[i].TightMultiply(factor);
        return new(coefficients);
    }

    internal RoundedPolynomial Power(int exponent)
    {
        var result = FromConstant(1);
        for (var i = 0; i < exponent; i++)
            result *= this;
        return result;
    }

    public static RoundedPolynomial operator +(RoundedPolynomial a, RoundedPolynomial b)
    {
        if (a.Coefficients.IsEmpty)
            return b;
        if (b.Coefficients.IsEmpty)
            return a;
        var result = new RoundedInterval[Math.Max(a.Coefficients.Length, b.Coefficients.Length)];
        for (var i = 0; i < result.Length; i++)
            result[i] = a.Coefficient(i).TightAdd(b.Coefficient(i));
        return new(result);
    }

    public static RoundedPolynomial operator -(RoundedPolynomial a, RoundedPolynomial b)
    {
        if (b.Coefficients.IsEmpty)
            return a;
        var result = new RoundedInterval[Math.Max(a.Coefficients.Length, b.Coefficients.Length)];
        for (var i = 0; i < result.Length; i++)
            result[i] = a.Coefficient(i).TightSubtract(b.Coefficient(i));
        return new(result);
    }

    public static RoundedPolynomial operator *(RoundedPolynomial a, RoundedPolynomial b)
    {
        var first = a.Coefficients;
        var second = b.Coefficients;
        if (first.IsEmpty || second.IsEmpty)
            return default;
        if (first.Length == 1)
            return b.Scale(first[0]);
        if (second.Length == 1)
            return a.Scale(second[0]);
        var result = new RoundedInterval[first.Length + second.Length - 1];
        for (var i = 0; i < first.Length; i++)
        for (var j = 0; j < second.Length; j++)
            result[i + j] = result[i + j].TightAdd(first[i].TightMultiply(second[j]));
        return new(result);
    }

    private RoundedInterval Coefficient(int index) => index < Coefficients.Length ? Coefficients[index] : default;
}
