// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the geometric queries in SmExtent3d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Bounds3d
{
    /// <summary>Maps normalized coordinates to the encoded extent without clamping.</summary>
    public Point3d Evaluate(double x, double y, double z) => new(_x.Evaluate(x), _y.Evaluate(y), _z.Evaluate(z));

    /// <summary>Inverts the normalized mapping. Returns false if any component falls outside zero through one.</summary>
    /// <remarks>A coordinate on a zero-length axis yields NaN. A coordinate off that axis yields a signed infinity.</remarks>
    public bool TryInvert(Point3d point, out Point3d parameters)
    {
        parameters = new((point.X - _x.Min) / _x.Length, (point.Y - _y.Min) / _y.Length, (point.Z - _z.Min) / _z.Length);
        return !(parameters.X < 0 || parameters.X > 1 || parameters.Y < 0 || parameters.Y > 1 ||
                 parameters.Z < 0 || parameters.Z > 1);
    }

    /// <summary>Clamps each coordinate using the encoded corners, with the maximum taking precedence.</summary>
    public Point3d Clamp(Point3d point) => new(_x.ClampEncoded(point.X), _y.ClampEncoded(point.Y), _z.ClampEncoded(point.Z));

    /// <summary>Snaps coordinates strictly within tolerance of an endpoint, favoring the maximum if both match.</summary>
    public Point3d SnapToBoundary(Point3d point, double tolerance = EffectiveZero) =>
        new(SnapAxis(_x, point.X, tolerance), SnapAxis(_y, point.Y, tolerance), SnapAxis(_z, point.Z, tolerance));

    /// <summary>Classifies the point along each axis.</summary>
    public (IntervalPointLocation X, IntervalPointLocation Y, IntervalPointLocation Z) Classify(
        Point3d point, double tolerance = EffectiveZero) =>
        (_x.Classify(point.X, tolerance), _y.Classify(point.Y, tolerance), _z.Classify(point.Z, tolerance));

    /// <summary>Whether the point is on any of the supporting face planes within tolerance.</summary>
    public bool IsOnBoundary(Point3d point, double tolerance = EffectiveZero) =>
        TryGetBoundaryInwardVector(point, out _, tolerance);

    /// <summary>Gets signed inward components for matching face planes, with a minimum face favored on each axis.</summary>
    public bool TryGetBoundaryInwardVector(Point3d point, out Vector3d inward, double tolerance = EffectiveZero)
    {
        inward = new(InwardComponent(_x, point.X, tolerance), InwardComponent(_y, point.Y, tolerance),
            InwardComponent(_z, point.Z, tolerance));
        return inward != default;
    }

    /// <summary>Returns the corners in SMLib's order. The Y coordinate varies fastest, then X, then Z.</summary>
    public IReadOnlyList<Point3d> GetCorners()
    {
        var corners = new Point3d[8];
        for (var index = 0; index < corners.Length; index++)
            corners[index] = Evaluate((index >> 1) & 1, index & 1, index >> 2);
        return corners;
    }

    /// <summary>Returns the twelve directed edge endpoint pairs in SMLib order.</summary>
    public IReadOnlyList<(Point3d Start, Point3d End)> GetEdges() => ConnectOrderedCorners(GetCorners());

    internal static IReadOnlyList<(Point3d Start, Point3d End)> ConnectOrderedCorners(IReadOnlyList<Point3d> corners) =>
    [
        (corners[0], corners[4]), (corners[4], corners[5]), (corners[5], corners[1]), (corners[1], corners[0]),
        (corners[2], corners[6]), (corners[6], corners[7]), (corners[7], corners[3]), (corners[3], corners[2]),
        (corners[0], corners[2]), (corners[4], corners[6]), (corners[5], corners[7]), (corners[1], corners[3]),
    ];

    /// <summary>Returns the three minimum then three maximum supporting face planes with inward normals.</summary>
    public IReadOnlyList<(Point3d Origin, Vector3d InwardNormal)> GetFacePlanes()
    {
        var min = Min;
        var max = Max;
        return
        [
            (min, new(1, 0, 0)), (min, new(0, 1, 0)), (min, new(0, 0, 1)),
            (max, new(-1, 0, 0)), (max, new(0, -1, 0)), (max, new(0, 0, -1)),
        ];
    }

    /// <summary>Returns the signed distance of the closest corner to a plane, or zero when the plane cuts the bounds.</summary>
    /// <param name="origin">A point on the plane.</param>
    /// <param name="unitNormal">The plane's unit normal, defining the positive side.</param>
    public double SignedDistanceToPlane(Point3d origin, Vector3d unitNormal)
    {
        var closest = LargeParameter;
        for (var i = 0; i < 8; i++)
        {
            var corner = Evaluate(i >> 2, (i >> 1) & 1, i & 1);
            var distance = unitNormal.Dot(corner.OffsetFrom(origin));
            if (closest < LargeParameter - 1 && distance * closest <= 0)
                return 0;
            if (Math.Abs(distance) < Math.Abs(closest))
                closest = distance;
        }
        return closest;
    }

    /// <summary>Returns the center and radius of the enclosing sphere and the radius of the centered inscribed sphere.</summary>
    public (Point3d Center, double Radius, double InscribedRadius) GetBoundingSphere()
    {
        var center = Evaluate(0.5, 0.5, 0.5);
        var fromCenter = Max.OffsetFrom(center);
        var minimumRadius = Math.Min(Math.Abs(fromCenter.X), Math.Min(Math.Abs(fromCenter.Y), Math.Abs(fromCenter.Z)));
        return (center, Math.Sqrt(fromCenter.LengthSquared), minimumRadius);
    }

    /// <summary>Bounds directions from this box toward the other box by a cone.</summary>
    /// <remarks>
    /// The axis is the displacement between centers for an exterior cone. For a full cone,
    /// the axis is unit length, with the positive Z axis used for nearly coincident centers.
    /// </remarks>
    public bool TryGetBoundingConeTo(Bounds3d other, out Vector3d axis, out double halfAngleRadians)
    {
        var half = Size.Scale(0.5);
        var min = other.Min.Along(half, -1);
        var max = other.Max.Along(half, 1);
        var dilated = new Bounds3d(min.X, min.Y, min.Z, max.X, max.Y, max.Z);
        var (center, radius, _) = dilated.GetBoundingSphere();
        var delta = center.OffsetFrom(Evaluate(0.5, 0.5, 0.5));
        var squaredLength = delta.LengthSquared;
        var distance = Math.Sqrt(squaredLength);
        var tolerance = EffectiveZero * (1 + center.MaximumMagnitude);
        if (distance < radius + tolerance)
        {
            halfAngleRadians = Math.PI;
            if (squaredLength > tolerance)
                return delta.TryUnitize(out axis);

            axis = new(0, 0, 1);
            return true;
        }

        axis = delta;
        halfAngleRadians = Math.Asin(radius / distance);
        return true;
    }

    /// <summary>Bisects the longest signed axis at its arithmetic midpoint.</summary>
    /// <remarks>Ties favor X, then Z over Y.</remarks>
    public (Bounds3d Lower, Bounds3d Upper, int Axis) SubdivideLongestAxis()
    {
        var size = Size;
        var axis = size.X >= size.Y && size.X >= size.Z ? 0 : size.Y > size.Z ? 1 : 2;
        var interval = GetAxis(axis);
        var midpoint = interval.Midpoint;
        return (WithAxis(axis, ParameterInterval.FromEndpoints(interval.Min, midpoint)),
            WithAxis(axis, ParameterInterval.FromEndpoints(midpoint, interval.Max)), axis);
    }

    /// <summary>Replaces unbounded endpoint encodings with finite sampling bounds.</summary>
    public Bounds3d ApproximateUnbounded(Point3d? center = null, double halfSize = 33) =>
        ApproximateUnbounded(out _, center, halfSize);

    /// <summary>Also returns a sampling box with additional padding at the originally unbounded faces.</summary>
    public Bounds3d ApproximateUnbounded(out Bounds3d expanded, Point3d? center = null, double halfSize = 33)
    {
        var x = _x.ApproximateUnboundedAxis(center?.X, halfSize, out var expandedX);
        var y = _y.ApproximateUnboundedAxis(center?.Y, halfSize, out var expandedY);
        var z = _z.ApproximateUnboundedAxis(center?.Z, halfSize, out var expandedZ);
        Empty.TryWithBounds(new(expandedX.Min, expandedY.Min, expandedZ.Min),
            new(expandedX.Max, expandedY.Max, expandedZ.Max), out expanded);
        return new(x.Ordered(), y.Ordered(), z.Ordered());
    }

    private static double SnapAxis(ParameterInterval axis, double value, double tolerance) =>
        value > axis.Max - tolerance && value < axis.Max + tolerance ? axis.Max : axis.Snap(value, tolerance);

    private static double InwardComponent(ParameterInterval axis, double value, double tolerance) =>
        Math.Abs(value - axis.Min) <= tolerance ? 1 : Math.Abs(value - axis.Max) <= tolerance ? -1 : 0;
}
