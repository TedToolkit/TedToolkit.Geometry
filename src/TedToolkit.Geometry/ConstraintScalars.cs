// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Num and Dual from SolidCore eval/constraint.rs.

using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry;

/// <summary>Represents the scalar arithmetic needed to evaluate constraint residuals.</summary>
/// <typeparam name="TSelf">The implementing scalar type.</typeparam>
public interface IConstraintScalar<TSelf> where TSelf : struct, IConstraintScalar<TSelf>
{
    /// <summary>Gets the ordinary scalar value used for geometric branch decisions.</summary>
    double Value { get; }

    /// <summary>Creates a constant independent of all unknowns.</summary>
    static abstract TSelf Constant(double value);

    /// <summary>Adds two scalars.</summary>
    static abstract TSelf operator +(TSelf left, TSelf right);

    /// <summary>Subtracts the right scalar from the left one.</summary>
    static abstract TSelf operator -(TSelf left, TSelf right);

    /// <summary>Negates a scalar.</summary>
    static abstract TSelf operator -(TSelf value);

    /// <summary>Multiplies two scalars.</summary>
    static abstract TSelf operator *(TSelf left, TSelf right);

    /// <summary>Divides the left scalar by the right one.</summary>
    static abstract TSelf operator /(TSelf left, TSelf right);

    /// <summary>Computes the square root.</summary>
    static abstract TSelf Sqrt(TSelf value);

    /// <summary>Computes the signed angle of (x, y) from the positive X axis in radians.</summary>
    static abstract TSelf Atan2(TSelf y, TSelf x);
}

/// <summary>Represents an ordinary double-precision scalar for constraint evaluation.</summary>
/// <param name="Value">The scalar value.</param>
public readonly record struct ConstraintReal(double Value) : IConstraintScalar<ConstraintReal>
{
    /// <inheritdoc />
    public static ConstraintReal Constant(double value) => new(value);
    /// <inheritdoc />
    public static ConstraintReal operator +(ConstraintReal left, ConstraintReal right) => new(left.Value + right.Value);
    /// <inheritdoc />
    public static ConstraintReal operator -(ConstraintReal left, ConstraintReal right) => new(left.Value - right.Value);
    /// <inheritdoc />
    public static ConstraintReal operator -(ConstraintReal value) => new(-value.Value);
    /// <inheritdoc />
    public static ConstraintReal operator *(ConstraintReal left, ConstraintReal right) => new(left.Value * right.Value);
    /// <inheritdoc />
    public static ConstraintReal operator /(ConstraintReal left, ConstraintReal right) => new(left.Value / right.Value);
    /// <inheritdoc />
    public static ConstraintReal Sqrt(ConstraintReal value) => new(Math.Sqrt(value.Value));
    /// <inheritdoc />
    public static ConstraintReal Atan2(ConstraintReal y, ConstraintReal x) => new(Math.Atan2(y.Value, x.Value));
}

/// <summary>Represents a double-precision value and its first partial derivatives with respect to local unknowns.</summary>
/// <remarks>Use the same derivative coordinate wherever the same unknown appears in a constraint.</remarks>
public readonly struct ConstraintDual : IConstraintScalar<ConstraintDual>
{
    /// <summary>Gets the number of derivative coordinates carried by each value.</summary>
    public const int DerivativeCount = 18;

    private readonly Gradient _gradient;

    private ConstraintDual(double value, Gradient gradient)
    {
        Value = value;
        _gradient = gradient;
    }

    /// <inheritdoc />
    public double Value { get; }

    /// <inheritdoc />
    public static ConstraintDual Constant(double value) => new(value, default);

    /// <summary>Creates an unknown with derivative one in its assigned coordinate.</summary>
    /// <param name="value">The current value of the unknown.</param>
    /// <param name="coordinate">Its zero-based derivative coordinate.</param>
    /// <exception cref="ArgumentOutOfRangeException">The coordinate is outside the derivative storage.</exception>
    public static ConstraintDual Variable(double value, int coordinate)
    {
        ValidateCoordinate(coordinate);
        Gradient gradient = default;
        gradient[coordinate] = 1;
        return new(value, gradient);
    }

    /// <summary>Gets the partial derivative with respect to one local unknown.</summary>
    /// <param name="coordinate">Its zero-based derivative coordinate.</param>
    /// <exception cref="ArgumentOutOfRangeException">The coordinate is outside the derivative storage.</exception>
    public double GetDerivative(int coordinate)
    {
        ValidateCoordinate(coordinate);
        return _gradient[coordinate];
    }

    /// <summary>Copies the derivatives to the first 18 positions in coordinate order.</summary>
    /// <param name="destination">Storage for at least 18 doubles.</param>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    public void CopyDerivatives(Span<double> destination)
    {
        if (destination.Length < DerivativeCount)
            throw new ArgumentException("The destination must have room for all derivative coordinates.", nameof(destination));
        ReadOnlySpan<double> gradient = _gradient;
        gradient.CopyTo(destination);
    }

    /// <inheritdoc />
    public static ConstraintDual operator +(ConstraintDual left, ConstraintDual right)
    {
        Gradient result = default;
        for (var i = 0; i < DerivativeCount; i++)
            result[i] = left._gradient[i] + right._gradient[i];
        return new(left.Value + right.Value, result);
    }

    /// <inheritdoc />
    public static ConstraintDual operator -(ConstraintDual left, ConstraintDual right)
    {
        Gradient result = default;
        for (var i = 0; i < DerivativeCount; i++)
            result[i] = left._gradient[i] - right._gradient[i];
        return new(left.Value - right.Value, result);
    }

    /// <inheritdoc />
    public static ConstraintDual operator -(ConstraintDual value) => value.WithDerivativeScale(-value.Value, -1);

    /// <inheritdoc />
    public static ConstraintDual operator *(ConstraintDual left, ConstraintDual right)
    {
        Gradient result = default;
        for (var i = 0; i < DerivativeCount; i++)
            result[i] = left._gradient[i] * right.Value + left.Value * right._gradient[i];
        return new(left.Value * right.Value, result);
    }

    /// <inheritdoc />
    /// <remarks>A zero divisor produces nonfinite values, which a constraint solver can reject.</remarks>
    public static ConstraintDual operator /(ConstraintDual left, ConstraintDual right)
    {
        var value = left.Value / right.Value;
        Gradient result = default;
        for (var i = 0; i < DerivativeCount; i++)
            result[i] = (left._gradient[i] - value * right._gradient[i]) / right.Value;
        return new(value, result);
    }

    /// <inheritdoc />
    /// <remarks>The root uses zero derivative scale at and below a root value of 1e-150.</remarks>
    public static ConstraintDual Sqrt(ConstraintDual value)
    {
        var root = Math.Sqrt(value.Value);
        return value.WithDerivativeScale(root, root > 1e-150 ? .5 / root : 0);
    }

    /// <inheritdoc />
    /// <remarks>The derivative is zero when the squared distance to the origin is at most 1e-300.</remarks>
    public static ConstraintDual Atan2(ConstraintDual y, ConstraintDual x)
    {
        var squared = y.Value * y.Value + x.Value * x.Value;
        Gradient result = default;
        if (squared > 1e-300)
            for (var i = 0; i < DerivativeCount; i++)
                result[i] = (x.Value * y._gradient[i] - y.Value * x._gradient[i]) / squared;
        return new(Math.Atan2(y.Value, x.Value), result);
    }

    private ConstraintDual WithDerivativeScale(double value, double scale)
    {
        Gradient result = default;
        for (var i = 0; i < DerivativeCount; i++)
            result[i] = _gradient[i] * scale;
        return new(value, result);
    }

    private static void ValidateCoordinate(int coordinate)
    {
        if ((uint)coordinate >= DerivativeCount)
            throw new ArgumentOutOfRangeException(nameof(coordinate));
    }

    [InlineArray(DerivativeCount)]
    private struct Gradient
    {
        private double _first;
    }
}
