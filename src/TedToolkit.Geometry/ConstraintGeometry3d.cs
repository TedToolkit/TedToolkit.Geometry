// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts vector and residual operations from SolidCore eval/constraint.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a spatial point or vector with ordinary or differentiable coordinates.</summary>
/// <typeparam name="T">The scalar used for its coordinates.</typeparam>
/// <param name="X">The X coordinate.</param>
/// <param name="Y">The Y coordinate.</param>
/// <param name="Z">The Z coordinate.</param>
public readonly record struct ConstraintVector3d<T>(T X, T Y, T Z) where T : struct, IConstraintScalar<T>
{
    /// <summary>Creates a constant operand from a spatial point.</summary>
    public static ConstraintVector3d<T> Constant(Point3d point) => new(T.Constant(point.X), T.Constant(point.Y), T.Constant(point.Z));

    /// <summary>Creates a constant operand from a spatial direction.</summary>
    public static ConstraintVector3d<T> Constant(Vector3d vector) => new(T.Constant(vector.X), T.Constant(vector.Y), T.Constant(vector.Z));

    /// <summary>Adds the coordinates of two operands.</summary>
    public static ConstraintVector3d<T> operator +(ConstraintVector3d<T> left, ConstraintVector3d<T> right) =>
        new(left.X + right.X, left.Y + right.Y, left.Z + right.Z);

    /// <summary>Subtracts the right operand's coordinates from the left operand.</summary>
    public static ConstraintVector3d<T> operator -(ConstraintVector3d<T> left, ConstraintVector3d<T> right) =>
        new(left.X - right.X, left.Y - right.Y, left.Z - right.Z);

    /// <summary>Negates all coordinates of an operand.</summary>
    public static ConstraintVector3d<T> operator -(ConstraintVector3d<T> vector) => new(-vector.X, -vector.Y, -vector.Z);

    /// <summary>Returns the scalar dot product with another operand.</summary>
    public T Dot(ConstraintVector3d<T> other) => X * other.X + Y * other.Y + Z * other.Z;

    /// <summary>Returns the right-handed cross product with another operand.</summary>
    public ConstraintVector3d<T> Cross(ConstraintVector3d<T> other) =>
        new(Y * other.Z - Z * other.Y, Z * other.X - X * other.Z, X * other.Y - Y * other.X);

    /// <summary>Returns the Euclidean length.</summary>
    public T Length() => T.Sqrt(Dot(this));

    /// <summary>Multiplies all coordinates by a scalar.</summary>
    public ConstraintVector3d<T> Scale(T scalar) => new(X * scalar, Y * scalar, Z * scalar);

    /// <summary>Writes the X, Y, and Z coordinates in that order.</summary>
    /// <param name="destination">Storage for at least three coordinates.</param>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    public void CopyTo(Span<T> destination)
    {
        if (destination.Length < 3)
            throw new ArgumentException("The destination must have room for three coordinates.", nameof(destination));
        destination[0] = X;
        destination[1] = Y;
        destination[2] = Z;
    }
}

/// <summary>Evaluates spatial constraint residuals and their optional derivatives.</summary>
public static partial class ConstraintGeometry3d
{
    /// <summary>Returns a constant weight equal to the length floored at 1e-9.</summary>
    public static T Weight<T>(T length) where T : struct, IConstraintScalar<T> =>
        T.Constant(length.Value > 1e-9 ? length.Value : 1e-9);

    /// <summary>Returns a constant weight from the geometric mean of two lengths, floored at 1e-9.</summary>
    public static T Size<T>(ConstraintVector3d<T> first, ConstraintVector3d<T> second) where T : struct, IConstraintScalar<T> =>
        Weight(T.Sqrt(first.Length() * second.Length()));

    /// <summary>Divides a vector by its length floored at 1e-12.</summary>
    public static ConstraintVector3d<T> Unit<T>(ConstraintVector3d<T> vector) where T : struct, IConstraintScalar<T> =>
        vector.Scale(InverseLength(vector));

    /// <summary>Returns the three residuals for membership in the infinite line through two points.</summary>
    /// <remarks>The residuals are (point − start) × (end − start) divided by the line length floored at 1e-12.
    /// A collapsed line has zero residuals at its current position and keeps the derivatives of the numerator.</remarks>
    public static ConstraintVector3d<T> PointOnLine<T>(ConstraintVector3d<T> point, ConstraintVector3d<T> start,
        ConstraintVector3d<T> end) where T : struct, IConstraintScalar<T>
    {
        var run = end - start;
        return (point - start).Cross(run).Scale(InverseLength(run));
    }

    /// <summary>Returns the center of the oriented circle through three spatial points.</summary>
    /// <remarks>Collinear or coincident points produce nonfinite coordinates.</remarks>
    public static ConstraintVector3d<T> Circumcenter<T>(ConstraintVector3d<T> first, ConstraintVector3d<T> second,
        ConstraintVector3d<T> third) where T : struct, IConstraintScalar<T>
    {
        var u = second - first;
        var v = third - first;
        var normal = u.Cross(v);
        return first + (normal.Cross(u).Scale(v.Dot(v)) + v.Cross(normal).Scale(u.Dot(u)))
            .Scale(T.Constant(.5) / normal.Dot(normal));
    }

    /// <summary>Returns the radius of the circle through three spatial points.</summary>
    /// <remarks>Collinear or coincident points produce a nonfinite radius.</remarks>
    public static T Circumradius<T>(ConstraintVector3d<T> first, ConstraintVector3d<T> second,
        ConstraintVector3d<T> third) where T : struct, IConstraintScalar<T> =>
        (second - first).Length() * (third - second).Length() * (first - third).Length() /
        (T.Constant(2) * (second - first).Cross(third - first).Length());

    /// <summary>Returns signed plane height and in-plane radial error relative to the circle through three points.</summary>
    /// <remarks>The circle normal follows the order of its three points. Degenerate circle operands produce nonfinite residuals.</remarks>
    public static (T Height, T RadialError) PointOnCircle<T>(ConstraintVector3d<T> point, ConstraintVector3d<T> first,
        ConstraintVector3d<T> second, ConstraintVector3d<T> third) where T : struct, IConstraintScalar<T>
    {
        var center = Circumcenter(first, second, third);
        var normal = Unit((second - first).Cross(third - first));
        var offset = point - center;
        var height = offset.Dot(normal);
        return (height, (offset - normal.Scale(height)).Length() - (first - center).Length());
    }

    /// <summary>Returns signed model-space distance along a plane's unit normal.</summary>
    public static T PlaneDistance<T>(ConstraintVector3d<T> point, ConstraintVector3d<T> origin,
        ConstraintVector3d<T> unitNormal) where T : struct, IConstraintScalar<T> => (point - origin).Dot(unitNormal);

    /// <summary>Returns the segment's signed angle to the plane in radians and its model-space length.</summary>
    public static (T Angle, T Length) PlaneAngle<T>(ConstraintVector3d<T> start, ConstraintVector3d<T> end,
        ConstraintVector3d<T> unitNormal) where T : struct, IConstraintScalar<T>
    {
        var run = end - start;
        return (T.Atan2(run.Dot(unitNormal), run.Cross(unitNormal).Length()), run.Length());
    }

    /// <summary>Reports whether the segment points into the negative side of the plane beyond the orientation tolerance.</summary>
    public static bool IsPlaneAngleReversed(Point3d start, Point3d end, Vector3d unitNormal)
    {
        var run = end.OffsetFrom(start);
        return run.Dot(unitNormal) < -1e-9 * Math.Max(Math.Sqrt(run.LengthSquared), 1);
    }

    /// <summary>Writes the weighted residuals for a segment held at a prescribed angle to a plane.</summary>
    /// <param name="start">The segment start.</param>
    /// <param name="end">The segment end.</param>
    /// <param name="unitNormal">The plane's unit normal.</param>
    /// <param name="reversed">Whether to use the opposite side of the plane for the driving angle.</param>
    /// <param name="angle">The desired angle, in radians from zero to pi/2.</param>
    /// <param name="destination">Storage for one residual, or three when the angle is within 1e-9 radians of pi/2.</param>
    /// <returns>The number of residuals written.</returns>
    /// <remarks>The right-angle case uses three direction residuals. The segment length is used as a constant weight.</remarks>
    /// <exception cref="ArgumentException">The destination is too short.</exception>
    public static int WritePlaneAngleResiduals<T>(ConstraintVector3d<T> start, ConstraintVector3d<T> end,
        ConstraintVector3d<T> unitNormal, bool reversed, double angle, Span<T> destination) where T : struct, IConstraintScalar<T>
    {
        var run = end - start;
        var weight = Weight(run.Length());
        var direction = Unit(run);
        if (reversed)
            unitNormal = -unitNormal;
        if (angle >= Math.PI / 2 - 1e-9)
        {
            (direction - unitNormal).Scale(weight).CopyTo(destination);
            return 3;
        }
        if (destination.IsEmpty)
            throw new ArgumentException("The destination must have room for one residual.", nameof(destination));
        destination[0] = (T.Atan2(direction.Dot(unitNormal), direction.Cross(unitNormal).Length()) - T.Constant(angle)) * weight;
        return 1;
    }

    private static T InverseLength<T>(ConstraintVector3d<T> vector) where T : struct, IConstraintScalar<T>
    {
        var length = vector.Length();
        return T.Constant(1) / (length.Value > 1e-12 ? length : T.Constant(1e-12));
    }
}
