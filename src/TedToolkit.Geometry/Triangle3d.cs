// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the triangle routines in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A spatial triangle parameterized from its first vertex toward its second and third vertices.</summary>
/// <param name="First">The vertex at parameters (0, 0).</param>
/// <param name="Second">The vertex at parameters (1, 0).</param>
/// <param name="Third">The vertex at parameters (0, 1).</param>
public readonly record struct Triangle3d(Point3d First, Point3d Second, Point3d Third)
{
    private const double EffectiveZero = 1e-12;

    /// <summary>Gets the squared area of the triangle.</summary>
    public double AreaSquared => Second.OffsetFrom(First).Cross(Third.OffsetFrom(First)).LengthSquared / 4;

    /// <summary>Evaluates the triangle's affine parameterization.</summary>
    public Point3d Evaluate(Point2d parameters) =>
        First.Along(Second.OffsetFrom(First), parameters.X).Along(Third.OffsetFrom(First), parameters.Y);

    /// <summary>Returns the closest triangle point, consistent barycentric parameters, and the distance to the input.</summary>
    /// <remarks>The parameters give the weights of the second and third vertices. A collapsed triangle is evaluated along its edges.</remarks>
    public (Point2d Parameters, Point3d Point, double Distance) ClosestPointTo(Point3d point)
    {
        var uAxis = Second.OffsetFrom(First);
        var vAxis = Third.OffsetFrom(First);
        var offset = point.OffsetFrom(First);
        var hasProjection = PlanarGeometry.TryDecomposeVector(uAxis, vAxis, offset, out var projection) ||
            TryProjectUsingNormal(uAxis, vAxis, offset, out projection);
        if (!hasProjection ||
            projection.X < 0 || projection.Y < 0 || projection.X + projection.Y > 1)
            return ClosestEdgePointTo(point);

        var parameters = new Point2d(projection.X, projection.Y);
        var closest = Evaluate(parameters);
        return (parameters, closest, Math.Sqrt(closest.OffsetFrom(point).LengthSquared));
    }

    /// <summary>Finds the coordinates of a triangle apex above its base from the three side lengths.</summary>
    /// <param name="baseLength">The length from the left base endpoint to the right base endpoint.</param>
    /// <param name="leftLength">The length from the left base endpoint to the apex.</param>
    /// <param name="rightLength">The length from the right base endpoint to the apex.</param>
    /// <param name="apex">The distance along the oriented base and the nonnegative height.</param>
    /// <returns>False when the side lengths are invalid or cannot satisfy the native decomposition tolerance.</returns>
    public static bool TryGetApex(double baseLength, double leftLength, double rightLength, out Point2d apex)
    {
        apex = default;
        if (!double.IsFinite(baseLength) || !double.IsFinite(leftLength) || !double.IsFinite(rightLength) ||
            baseLength <= EffectiveZero || leftLength < 0 || rightLength < 0 ||
            leftLength + rightLength < baseLength + EffectiveZero * (1 + baseLength))
            return false;

        var rightSquared = rightLength * rightLength;
        var offsetFromRight = (leftLength * leftLength - rightSquared - baseLength * baseLength) / (-2 * baseLength);
        if (Math.Abs(offsetFromRight) > rightLength)
            return false;

        var height = Math.Sqrt(rightSquared - offsetFromRight * offsetFromRight);
        var abscissa = baseLength - offsetFromRight;
        if (!double.IsFinite(height) || !double.IsFinite(abscissa))
            return false;

        apex = new(abscissa, height);
        return true;
    }

    private (Point2d Parameters, Point3d Point, double Distance) ClosestEdgePointTo(Point3d point)
    {
        // For a projection outside the triangle, the closest point lies on its boundary.
        var towardSecond = new LineSegment3d(First, Second).ClosestPointTo(point);
        var towardThird = new LineSegment3d(First, Third).ClosestPointTo(point);
        var oppositeFirst = new LineSegment3d(Second, Third).ClosestPointTo(point);

        Point2d parameters;
        if (towardSecond.Distance <= towardThird.Distance && towardSecond.Distance <= oppositeFirst.Distance)
            parameters = new(towardSecond.Parameter, 0);
        else if (towardThird.Distance <= oppositeFirst.Distance)
            parameters = new(0, towardThird.Parameter);
        else
            parameters = new(1 - oppositeFirst.Parameter, oppositeFirst.Parameter);

        var closest = Evaluate(parameters);
        return (parameters, closest, Math.Sqrt(closest.OffsetFrom(point).LengthSquared));
    }

    private static bool TryProjectUsingNormal(Vector3d uAxis, Vector3d vAxis, Vector3d offset, out Vector2d projection)
    {
        // A thin triangle can lose its determinant in the dot product system and still have a nonzero normal.
        projection = default;
        var normal = uAxis.Cross(vAxis);
        var squaredLength = normal.LengthSquared;
        if (!(squaredLength > 0) || !double.IsFinite(squaredLength))
            return false;

        var u = offset.Cross(vAxis).Dot(normal) / squaredLength;
        var v = uAxis.Cross(offset).Dot(normal) / squaredLength;
        if (!double.IsFinite(u) || !double.IsFinite(v))
            return false;
        projection = new(u, v);
        return true;
    }
}
