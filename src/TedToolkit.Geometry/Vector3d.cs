// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Vector arithmetic used by the frame adapts USD BRep v1.0.2's SmVector3d.

namespace TedToolkit.Geometry;

/// <summary>
/// A three-dimensional vector with double-precision components.
/// </summary>
/// <param name="X">The X component.</param>
/// <param name="Y">The Y component.</param>
/// <param name="Z">The Z component.</param>
public readonly record struct Vector3d(double X, double Y, double Z)
{
    internal bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);

    /// <summary>Gets the squared Euclidean length.</summary>
    public double LengthSquared => Dot(this);

    /// <summary>Gets the Euclidean length.</summary>
    public double Length => double.Hypot(double.Hypot(X, Y), Z);

    internal double MaximumMagnitude => Math.Max(Math.Abs(X), Math.Max(Math.Abs(Y), Math.Abs(Z)));

    /// <summary>Returns the dot product with another vector.</summary>
    public double Dot(Vector3d other) => X * other.X + Y * other.Y + Z * other.Z;

    /// <summary>Returns the right-handed cross product with another vector.</summary>
    public Vector3d Cross(Vector3d other) => new(
        Y * other.Z - Z * other.Y,
        Z * other.X - X * other.Z,
        X * other.Y - Y * other.X);

    internal Vector3d Scale(double factor) => new(X * factor, Y * factor, Z * factor);

    internal Vector3d Divide(double divisor) => new(X / divisor, Y / divisor, Z / divisor);

    internal Vector3d Add(Vector3d other) => new(X + other.X, Y + other.Y, Z + other.Z);

    internal Vector3d Subtract(Vector3d other) => new(X - other.X, Y - other.Y, Z - other.Z);

    internal double AngleTo(Vector3d other) =>
        Math.Atan2(Math.Sqrt(Cross(other).LengthSquared), Dot(other));

    internal Point3d AsPoint() => new(X, Y, Z);

    internal bool TryNormalizeDirection(out Vector3d unit) => TryGetLengthAndDirection(out _, out unit);

    /// <summary>Gets the length and the unit direction of a nonzero finite vector.</summary>
    /// <param name="length">The vector length, possibly positive infinity if the length exceeds double precision.</param>
    /// <param name="direction">The unit direction on success.</param>
    /// <returns>True for finite vectors with at least one nonzero component.</returns>
    public bool TryGetLengthAndDirection(out double length, out Vector3d direction)
    {
        length = 0;
        direction = default;
        if (!IsFinite || this == default)
            return false;

        var scale = MaximumMagnitude;
        var scaled = Divide(scale);
        var scaledLength = scaled.Length;
        direction = scaled.Divide(scaledLength);
        length = scale * scaledLength;
        return true;
    }

    /// <summary>Differentiates the cross product with another vector by the product rule.</summary>
    /// <param name="other">The other vector at the same parameter.</param>
    /// <param name="derivative">The derivative of this vector.</param>
    /// <param name="otherDerivative">The derivative of the other vector.</param>
    public Vector3d CrossDerivative(Vector3d other, Vector3d derivative, Vector3d otherDerivative) =>
        derivative.Cross(other).Add(Cross(otherDerivative));

    /// <summary>Solves two equations of the form X·u + Y·v = Z.</summary>
    /// <param name="first">The first equation's coefficients and right-hand side.</param>
    /// <param name="second">The second equation's coefficients and right-hand side.</param>
    /// <param name="solution">The coordinates (u, v) on success.</param>
    /// <returns>True for a nonsingular finite system with a representable solution.</returns>
    public static bool TrySolveLinearEquations(Vector3d first, Vector3d second, out Point2d solution)
    {
        const double minimumPivot = 1e-24;
        solution = default;
        var determinant = second.Y * first.X - second.X * first.Y;
        if (!first.IsFinite || !second.IsFinite || !double.IsFinite(determinant) || Math.Abs(determinant) < minimumPivot)
            return false;
        var pivot = Math.Abs(first.X) > Math.Abs(second.X) ? first : second;
        if (Math.Abs(pivot.X) < minimumPivot)
            return false;
        var v = (second.Z * first.X - second.X * first.Z) / determinant;
        var u = (pivot.Z - pivot.Y * v) / pivot.X;
        if (!double.IsFinite(u) || !double.IsFinite(v))
            return false;
        solution = new(u, v);
        return true;
    }

    internal bool TryUnitize(out Vector3d unit)
    {
        var squared = LengthSquared;
        if (squared < 1e-24 || !double.IsFinite(squared))
        {
            unit = new Vector3d(0, 0, 1);
            return false;
        }

        var length = Math.Sqrt(squared);
        unit = Math.Abs(squared - 1.0) > 1e-24 ? new Vector3d(X / length, Y / length, Z / length) : this;
        return true;
    }
}
