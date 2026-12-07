// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the line and plane queries in SolidCore's nurbs/geom.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The result of intersecting a line or a line interval with a plane.</summary>
public enum LinePlaneIntersectionKind
{
    /// <summary>The line is parallel to the plane, including a line contained in it.</summary>
    Parallel,

    /// <summary>The supporting line meets the plane beyond the specified interval.</summary>
    OutsideInterval,

    /// <summary>The line meets the plane within the specified interval.</summary>
    Hit,
}

/// <summary>The classification of a line-plane intersection and its available coordinates.</summary>
/// <param name="Kind">Whether there is a single crossing and whether it is within the interval.</param>
/// <param name="Parameter">The natural line parameter of the crossing, or null for parallelism.</param>
/// <param name="Point">The crossing point for a hit, otherwise null.</param>
public readonly record struct LinePlaneIntersection(LinePlaneIntersectionKind Kind, double? Parameter, Point3d? Point);

/// <summary>The closest points on two supporting lines and their parameters.</summary>
/// <param name="FirstParameter">The natural parameter on the first line.</param>
/// <param name="SecondParameter">The natural parameter on the second line.</param>
/// <param name="FirstPoint">The closest point on the first line.</param>
/// <param name="SecondPoint">The closest point on the second line.</param>
public readonly record struct LineClosestApproach(double FirstParameter, double SecondParameter,
    Point3d FirstPoint, Point3d SecondPoint)
{
    /// <summary>The midpoint between the closest points. For intersecting lines, this is their crossing.</summary>
    public Point3d Midpoint => FirstPoint.Midpoint(SecondPoint);
}

public readonly partial record struct Line3d
{
    /// <summary>Classifies the crossing of this line with a plane.</summary>
    /// <param name="plane">The finite plane. Its normal is normalized for the angular test.</param>
    /// <param name="interval">The closed interval in natural line parameters, or null for the whole line.</param>
    /// <returns>The hit, the parameter outside the interval, or the parallel classification.</returns>
    /// <exception cref="ArgumentException">The line or plane has nonfinite data or a zero direction or normal.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval is empty or has a nonfinite endpoint.</exception>
    /// <exception cref="ArithmeticException">A required parameter or position exceeds the representable range.</exception>
    public LinePlaneIntersection Intersect(Plane3d plane, ParameterInterval? interval = null) =>
        IntersectCore(Origin, ReadSpatialDirection(Direction), plane, interval);

    /// <summary>Projects a point perpendicularly onto this line without clipping the foot.</summary>
    /// <param name="point">The finite point to project.</param>
    /// <param name="interval">The closed interval in natural line parameters, or null for the whole line.</param>
    /// <returns>The perpendicular parameter and the projected point if the parameter is within the interval.</returns>
    /// <exception cref="ArgumentException">The line or point has nonfinite data, or the line has zero direction.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval is empty or has a nonfinite endpoint.</exception>
    /// <exception cref="ArithmeticException">A required parameter or position exceeds the representable range.</exception>
    public (double Parameter, Point3d? Point) ProjectPoint(Point3d point, ParameterInterval? interval = null) =>
        ProjectPointCore(Origin, ReadSpatialDirection(Direction), point, interval);

    /// <summary>Finds the two points of closest approach on the supporting lines.</summary>
    /// <param name="other">The other line.</param>
    /// <param name="interval">The optional closed interval for this line.</param>
    /// <param name="otherInterval">The optional closed interval for the other line.</param>
    /// <returns>The pair, or null for parallel directions or an exterior foot on either line.</returns>
    /// <remarks>The intervals filter the unconstrained pair. For skew lines the two points are distinct.</remarks>
    /// <exception cref="ArgumentException">A line contains nonfinite data or has a zero direction.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval is empty or has a nonfinite endpoint.</exception>
    /// <exception cref="ArithmeticException">A required parameter or position exceeds the representable range.</exception>
    public LineClosestApproach? FindClosestApproach(Line3d other, ParameterInterval? interval = null,
        ParameterInterval? otherInterval = null) =>
        FindClosestApproachCore(Origin, ReadSpatialDirection(Direction), other.Origin, ReadSpatialDirection(other.Direction),
            interval, otherInterval);

    internal static LinePlaneIntersection IntersectCore(Point3d origin, ScaledVector3d direction,
        Plane3d plane, ParameterInterval? interval)
    {
        ValidateSpatialInterval(interval, nameof(interval));
        var start = ReadSpatialOrigin(origin, direction);
        var normal = plane.ReadUnitNormal();
        var denominator = direction.Dot(normal);
        if (Math.Abs(denominator.Divide(direction.Length).ToDouble()) < 1e-9)
            return new(LinePlaneIntersectionKind.Parallel, null, null);

        var offset = ScaledVector3d.From(plane.Origin.OffsetFrom(default)).Subtract(start);
        var crossing = offset.Dot(normal).Divide(denominator);
        var parameter = ReadSpatialParameter(crossing);
        if (IsOutside(interval, parameter))
            return new(LinePlaneIntersectionKind.OutsideInterval, parameter, null);
        return new(LinePlaneIntersectionKind.Hit, parameter, ReadSpatialPoint(start.Add(direction.Scale(crossing))));
    }

    internal static (double Parameter, Point3d? Point) ProjectPointCore(Point3d origin, ScaledVector3d direction,
        Point3d point, ParameterInterval? interval)
    {
        ValidateSpatialInterval(interval, nameof(interval));
        if (!point.IsFinite)
            throw new ArgumentException("The projected point must be finite.", nameof(point));
        var start = ReadSpatialOrigin(origin, direction);
        var offset = ScaledVector3d.From(point.OffsetFrom(default)).Subtract(start);
        var foot = offset.Dot(direction).Divide(direction.Dot(direction));
        var parameter = ReadSpatialParameter(foot);
        return (parameter, IsOutside(interval, parameter) ? null : ReadSpatialPoint(start.Add(direction.Scale(foot))));
    }

    internal static LineClosestApproach? FindClosestApproachCore(Point3d firstOrigin, ScaledVector3d firstDirection,
        Point3d secondOrigin, ScaledVector3d secondDirection, ParameterInterval? interval, ParameterInterval? otherInterval)
    {
        ValidateSpatialInterval(interval, nameof(interval));
        ValidateSpatialInterval(otherInterval, nameof(otherInterval));
        var first = ReadSpatialOrigin(firstOrigin, firstDirection);
        var second = ReadSpatialOrigin(secondOrigin, secondDirection);
        var cross = firstDirection.Cross(secondDirection);
        var determinant = cross.Dot(cross);
        var squaredLengths = firstDirection.Dot(firstDirection).Multiply(secondDirection.Dot(secondDirection));
        if (determinant.Divide(squaredLengths).ToDouble() < 1e-12)
            return null;

        var chord = second.Subtract(first);
        var firstFoot = chord.Cross(secondDirection).Dot(cross).Divide(determinant);
        var secondFoot = chord.Cross(firstDirection).Dot(cross).Divide(determinant);
        var firstParameter = ReadSpatialParameter(firstFoot);
        var secondParameter = ReadSpatialParameter(secondFoot);
        if (IsOutside(interval, firstParameter) || IsOutside(otherInterval, secondParameter))
            return null;
        return new(firstParameter, secondParameter, ReadSpatialPoint(first.Add(firstDirection.Scale(firstFoot))),
            ReadSpatialPoint(second.Add(secondDirection.Scale(secondFoot))));
    }

    private static ScaledVector3d ReadSpatialOrigin(Point3d origin, ScaledVector3d direction)
    {
        if (!origin.IsFinite || direction.IsZero)
            throw new ArgumentException("The line requires a finite origin and nonzero direction.");
        return ScaledVector3d.From(origin.OffsetFrom(default));
    }

    private static ScaledVector3d ReadSpatialDirection(Vector3d direction) => direction.IsFinite
        ? ScaledVector3d.From(direction)
        : throw new ArgumentException("The line direction must be finite.");

    private static double ReadSpatialParameter(ScaledNumber value)
    {
        var parameter = value.ToDouble();
        return double.IsFinite(parameter) && (parameter != 0 || value.IsZero)
            ? parameter : throw new ArithmeticException("The line parameter exceeds the representable range.");
    }

    internal static Point3d ReadSpatialPoint(ScaledVector3d value)
    {
        var point = value.ToVector().AsPoint();
        return point.IsFinite ? point : throw new ArithmeticException("The point exceeds the finite range.");
    }

    private static void ValidateSpatialInterval(ParameterInterval? interval, string name)
    {
        if (interval is { } bounds && !(bounds.Min <= bounds.Max && double.IsFinite(bounds.Min) && double.IsFinite(bounds.Max)))
            throw new ArgumentOutOfRangeException(name);
    }

    private static bool IsOutside(ParameterInterval? interval, double parameter) =>
        interval is { } bounds && (parameter < bounds.Min || parameter > bounds.Max);
}
