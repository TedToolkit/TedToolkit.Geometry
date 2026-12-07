// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/vector2d.rs.

namespace TedToolkit.Geometry;

/// <summary>A two-dimensional vector with double-precision components.</summary>
/// <param name="X">The X component.</param>
/// <param name="Y">The Y component.</param>
public readonly record struct Vector2d(double X, double Y)
{
    private const double ZeroTolerance = 1e-12;
    private const double SquaredZeroTolerance = 1e-24;

    /// <summary>Gets the squared Euclidean length.</summary>
    public double LengthSquared => Dot(this);

    /// <summary>Gets the Euclidean length.</summary>
    public double Length => Math.Sqrt(LengthSquared);

    /// <summary>Gets the largest absolute component.</summary>
    public double MaximumMagnitude => Math.Max(Math.Abs(X), Math.Abs(Y));

    /// <summary>Gets the X or Y component by its zero-based index.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside the range 0 through 1.</exception>
    public double this[int index] => index switch
    {
        0 => X,
        1 => Y,
        _ => throw new ArgumentOutOfRangeException(nameof(index)),
    };

    /// <summary>Computes the dot product of this vector and <paramref name="other"/>.</summary>
    public double Dot(Vector2d other) => X * other.X + Y * other.Y;

    /// <summary>Computes the signed area of the parallelogram spanned by this vector and <paramref name="other"/>.</summary>
    public double Cross(Vector2d other) => X * other.Y - Y * other.X;

    /// <summary>Returns the vector rotated counterclockwise by <paramref name="radians"/>.</summary>
    public Vector2d Rotate(double radians)
    {
        var (sin, cos) = Math.SinCos(radians);
        return new(cos * X - sin * Y, sin * X + cos * Y);
    }

    /// <summary>Returns a vector with the X and Y components exchanged.</summary>
    public Vector2d SwapXY() => new(Y, X);

    /// <summary>Projects a spatial vector onto the XY plane.</summary>
    public static Vector2d FromXY(Vector3d vector) => new(vector.X, vector.Y);

    /// <summary>Determines whether the squared length is strictly below the square of the tolerance.</summary>
    public bool IsNearZero(double tolerance = ZeroTolerance) => LengthSquared < tolerance * tolerance;

    /// <summary>Determines whether the sum of the component differences is below the relative tolerance of this vector.</summary>
    /// <remarks>The threshold is 1e-12 times one plus this vector's largest absolute component.</remarks>
    public bool ApproximatelyEquals(Vector2d other) =>
        Math.Abs(X - other.X) + Math.Abs(Y - other.Y) < ZeroTolerance * (1 + MaximumMagnitude);

    /// <summary>Determines whether the sum of the component differences reaches the relative tolerance of this vector.</summary>
    /// <remarks>A NaN difference causes both approximate comparisons to return false.</remarks>
    public bool IsOutsideRelativeTolerance(Vector2d other) =>
        Math.Abs(X - other.X) + Math.Abs(Y - other.Y) >= ZeroTolerance * (1 + MaximumMagnitude);

    /// <summary>Divides the vector by a scalar with a component-relative guard.</summary>
    /// <param name="divisor">The scalar divisor.</param>
    /// <returns>The original vector when the divisor magnitude is below 1e-12 times either component magnitude.
    /// Otherwise the result contains the component-wise IEEE 754 quotients.</returns>
    public Vector2d DivideWithTolerance(double divisor) =>
        Math.Abs(divisor) < ZeroTolerance * Math.Abs(X) || Math.Abs(divisor) < ZeroTolerance * Math.Abs(Y)
            ? this : new(X / divisor, Y / divisor);

    /// <summary>Normalizes a finite vector with a squared length of at least 1e-24.</summary>
    /// <param name="unit">The normalized vector on success or the zero vector on failure.</param>
    /// <returns>Whether the vector could be normalized.</returns>
    public bool TryUnitize(out Vector2d unit)
    {
        unit = default;
        var squared = LengthSquared;
        if (squared < SquaredZeroTolerance || !double.IsFinite(squared))
            return false;
        var length = Math.Sqrt(squared);
        unit = Math.Abs(squared - 1) > SquaredZeroTolerance ? new(X / length, Y / length) : this;
        return true;
    }

    /// <summary>Computes the unsigned angle in radians from this vector to <paramref name="other"/>.</summary>
    /// <param name="other">The second vector.</param>
    /// <param name="radians">The angle in [0, π] on success or zero on failure.</param>
    /// <returns>Whether both vectors have a finite squared length greater than 1e-24 and the angle is finite.</returns>
    public bool TryGetAngleTo(Vector2d other, out double radians)
    {
        radians = 0;
        var firstSquared = LengthSquared;
        var secondSquared = other.LengthSquared;
        if (!(firstSquared > SquaredZeroTolerance && secondSquared > SquaredZeroTolerance) ||
            !double.IsFinite(firstSquared) || !double.IsFinite(secondSquared))
            return false;

        var projection = Dot(other);
        var cosineSquared = projection * projection / firstSquared / secondSquared;
        if (!double.IsFinite(cosineSquared))
        {
            // Scale finite long vectors before squaring their dot and cross products.
            var first = new Vector2d(X / Math.Sqrt(firstSquared), Y / Math.Sqrt(firstSquared));
            var second = new Vector2d(other.X / Math.Sqrt(secondSquared), other.Y / Math.Sqrt(secondSquared));
            radians = Math.Atan2(Math.Abs(first.Cross(second)), first.Dot(second));
            return true;
        }

        if (cosineSquared < .81)
        {
            radians = Math.Acos(Math.CopySign(Math.Sqrt(cosineSquared), projection));
            return true;
        }

        var cross = Cross(other);
        var sine = Math.Min(1, Math.Sqrt(cross * cross / firstSquared / secondSquared));
        var angle = Math.Asin(sine);
        radians = projection < 0 ? Math.PI - angle : angle;
        return true;
    }

    /// <summary>Computes the counterclockwise angle in radians from this vector to <paramref name="other"/>.</summary>
    /// <param name="other">The second vector.</param>
    /// <param name="radians">The angle in [0, 2π) on success or zero on failure.</param>
    /// <returns>Whether the angle can be computed from both directions.</returns>
    /// <remarks>Small negative cross products snap to zero for aligned directions and π for opposed directions.</remarks>
    public bool TryGetCounterClockwiseAngleTo(Vector2d other, out double radians)
    {
        if (!TryGetAngleTo(other, out radians))
            return false;
        var cross = Cross(other);
        var scaledZero = ZeroTolerance * (1 + Math.Max(MaximumMagnitude, other.MaximumMagnitude));
        if (cross < -2 * scaledZero)
        {
            radians = Math.Tau - radians;
            if (radians == Math.Tau)
                radians = 0;
        }
        else if (cross < 0)
            radians = radians < .1 ? 0 : Math.PI;
        return true;
    }

    /// <summary>Adds two vectors component by component.</summary>
    public static Vector2d operator +(Vector2d left, Vector2d right) => new(left.X + right.X, left.Y + right.Y);

    /// <summary>Subtracts two vectors component by component.</summary>
    public static Vector2d operator -(Vector2d left, Vector2d right) => new(left.X - right.X, left.Y - right.Y);

    /// <summary>Reverses the vector.</summary>
    public static Vector2d operator -(Vector2d vector) => new(-vector.X, -vector.Y);

    /// <summary>Scales the vector by a scalar.</summary>
    public static Vector2d operator *(Vector2d vector, double factor) => new(vector.X * factor, vector.Y * factor);

    /// <summary>Scales the vector by a scalar.</summary>
    public static Vector2d operator *(double factor, Vector2d vector) => vector * factor;
}
