// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmExtent3d.h and SmExtent3d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Double-precision axis-aligned bounds in three dimensions. The default value is empty.</summary>
public readonly partial record struct Bounds3d
{
    private const double EffectiveZero = 1e-12;
    private const double Undefined = 1.23456e-61;
    private const double LargeParameter = 1e20;
    private readonly ParameterInterval _x;
    private readonly ParameterInterval _y;
    private readonly ParameterInterval _z;

    internal Bounds3d(ParameterInterval x, ParameterInterval y, ParameterInterval z)
    {
        _x = x;
        _y = y;
        _z = z;
    }

    /// <summary>Creates bounds by ordering the coordinates of two points along each axis.</summary>
    public Bounds3d(Point3d first, Point3d second)
        : this(new ParameterInterval(first.X, second.X), new ParameterInterval(first.Y, second.Y),
            new ParameterInterval(first.Z, second.Z))
    {
    }

    /// <summary>Creates bounds whose corners both equal the supplied point.</summary>
    public Bounds3d(Point3d point) : this(point, point) { }

    /// <summary>Creates bounds from the encoded minimum and maximum corners in the supplied order.</summary>
    public Bounds3d(double xMin, double yMin, double zMin, double xMax, double yMax, double zMax)
        : this(ParameterInterval.FromEndpoints(xMin, xMax), ParameterInterval.FromEndpoints(yMin, yMax),
            ParameterInterval.FromEndpoints(zMin, zMax))
    {
    }

    /// <summary>The initial extent used before any point has been included.</summary>
    public static Bounds3d Empty => default;

    /// <summary>The extent with all boundaries represented by SMLib's unbounded encodings.</summary>
    public static Bounds3d Unbounded => new(ParameterInterval.Unbounded, ParameterInterval.Unbounded, ParameterInterval.Unbounded);

    /// <summary>The minimum corner.</summary>
    public Point3d Min => new(_x.Min, _y.Min, _z.Min);

    /// <summary>The arithmetic midpoint of the encoded corners.</summary>
    public Point3d Midpoint => new(_x.Midpoint, _y.Midpoint, _z.Midpoint);

    /// <summary>The maximum corner.</summary>
    public Point3d Max => new(_x.Max, _y.Max, _z.Max);

    /// <summary>The ordered interval on the X axis.</summary>
    public ParameterInterval X => _x.Ordered();

    /// <summary>The ordered interval on the Y axis.</summary>
    public ParameterInterval Y => _y.Ordered();

    /// <summary>The ordered interval on the Z axis.</summary>
    public ParameterInterval Z => _z.Ordered();

    /// <summary>The projection onto the XY plane, preserving the order of the encoded endpoints.</summary>
    public Bounds2d XY => new(_x, _y);

    /// <summary>The projection onto the YZ plane, preserving the order of the encoded endpoints.</summary>
    public Bounds2d YZ => new(_y, _z);

    /// <summary>The projection onto the XZ plane, preserving the order of the encoded endpoints.</summary>
    public Bounds2d XZ => new(_x, _z);

    /// <summary>The signed lengths along the respective axes.</summary>
    public Vector3d Size => new(_x.Length, _y.Length, _z.Length);

    /// <summary>The largest signed axis length.</summary>
    public double MaximumLength => Math.Max(_x.Length, Math.Max(_y.Length, _z.Length));

    /// <summary>The largest absolute coordinate of either encoded corner.</summary>
    public double MaximumMagnitude => Math.Max(_x.MaximumMagnitude, Math.Max(_y.MaximumMagnitude, _z.MaximumMagnitude));

    /// <summary>Whether all the axes use the initial endpoint encoding.</summary>
    public bool IsInitial => _x.IsInitial && _y.IsInitial && _z.IsInitial;

    /// <summary>Whether any axis has a reversed endpoint pair.</summary>
    public bool HasNegativeVolume => _x.HasNegativeLength || _y.HasNegativeLength || _z.HasNegativeLength;

    /// <summary>Whether every axis has a strictly positive length.</summary>
    public bool HasPositiveVolume => _x.Min < _x.Max && _y.Min < _y.Max && _z.Min < _z.Max;

    /// <summary>Whether the XY projection has strictly positive lengths on both axes.</summary>
    public bool HasPositiveXYArea => _x.Min < _x.Max && _y.Min < _y.Max;

    /// <summary>Whether every encoded maximum is at or above its corresponding minimum.</summary>
    public bool IsValid => _x.Min <= _x.Max && _y.Min <= _y.Max && _z.Min <= _z.Max;

    /// <summary>Whether all endpoints avoid the native undefined encodings.</summary>
    public bool IsDefined => IsAxisDefined(_x) && IsAxisDefined(_y) && IsAxisDefined(_z);

    /// <summary>Which of the endpoints on each axis represent unbounded limits.</summary>
    public (IntervalBoundaryKind X, IntervalBoundaryKind Y, IntervalBoundaryKind Z) BoundaryKinds =>
        (_x.BoundaryKind, _y.BoundaryKind, _z.BoundaryKind);

    /// <summary>Whether all axes are bounded on both sides.</summary>
    public bool IsBounded => _x.IsBounded && _y.IsBounded && _z.IsBounded;

    /// <summary>Whether at least one axis has a bounded endpoint.</summary>
    public bool HasBounds => _x.HasBounds || _y.HasBounds || _z.HasBounds;

    /// <summary>Gets the unmodified endpoint pair for axis zero (X), one (Y), or two (Z).</summary>
    /// <exception cref="ArgumentOutOfRangeException">The axis is outside the supported range.</exception>
    public ParameterInterval GetAxis(int axis) => axis switch
    {
        0 => _x,
        1 => _y,
        2 => _z,
        _ => throw new ArgumentOutOfRangeException(nameof(axis)),
    };

    internal Bounds3d RemapSignedAxes((int First, int Second, int Third) axes) =>
        new(GetSignedAxis(axes.First), GetSignedAxis(axes.Second), GetSignedAxis(axes.Third));

    private ParameterInterval GetSignedAxis(int axis)
    {
        var interval = GetAxis(Math.Abs(axis) - 1);
        return axis > 0 ? interval : interval.Negate();
    }

    /// <summary>Expands the bounds to include a position.</summary>
    public Bounds3d Include(Point3d point) => new(_x.Include(point.X), _y.Include(point.Y), _z.Include(point.Z));

    /// <summary>Replaces both corners if they are ordered on every axis, or retains this value on failure.</summary>
    public bool TryWithBounds(Point3d min, Point3d max, out Bounds3d result)
    {
        var valid = !(min.X > max.X || min.Y > max.Y || min.Z > max.Z);
        result = valid ? new(min.X, min.Y, min.Z, max.X, max.Y, max.Z) : this;
        return valid;
    }

    /// <summary>Replaces the encoded interval on the X axis.</summary>
    public Bounds3d WithX(ParameterInterval interval) => new(interval, _y, _z);

    /// <summary>Replaces the encoded interval on the Y axis.</summary>
    public Bounds3d WithY(ParameterInterval interval) => new(_x, interval, _z);

    /// <summary>Replaces the encoded interval on the Z axis.</summary>
    public Bounds3d WithZ(ParameterInterval interval) => new(_x, _y, interval);

    /// <summary>Replaces the indexed minimum if it is at or below the current maximum.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="axis"/> is outside zero through two.</exception>
    public bool TryWithMinimum(int axis, double value, out Bounds3d result)
    {
        var valid = GetAxis(axis).TryWithMinimum(value, out var interval);
        result = WithAxis(axis, interval);
        return valid;
    }

    /// <summary>Replaces the indexed maximum if it is at or above the current minimum.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="axis"/> is outside zero through two.</exception>
    public bool TryWithMaximum(int axis, double value, out Bounds3d result)
    {
        var valid = GetAxis(axis).TryWithMaximum(value, out var interval);
        result = WithAxis(axis, interval);
        return valid;
    }

    /// <summary>Moves each bounded endpoint outward by the supplied signed distance.</summary>
    public Bounds3d Expand(double distance) => new(_x.Expand(distance), _y.Expand(distance), _z.Expand(distance));

    /// <summary>Expands each axis by the signed length of that axis multiplied by the factor.</summary>
    public Bounds3d ExpandRelative(double factor) =>
        new(_x.ExpandRelative(factor), _y.ExpandRelative(factor), _z.ExpandRelative(factor));

    /// <summary>Scales all bounded endpoints, preserving their encoded order.</summary>
    /// <remarks>Omitted factors use the X factor.</remarks>
    public Bounds3d Scale(double xFactor, double? yFactor = null, double? zFactor = null) =>
        new(_x.ScaleUnordered(xFactor), _y.ScaleUnordered(yFactor ?? xFactor), _z.ScaleUnordered(zFactor ?? xFactor));

    /// <summary>Returns the axis-aligned enclosure of both extents.</summary>
    public Bounds3d Union(Bounds3d other) => new(_x.Union(other._x), _y.Union(other._y), _z.Union(other._z));

    /// <summary>Finds the common extent, with an empty result when the two operands are disjoint.</summary>
    public bool TryIntersect(Bounds3d other, out Bounds3d result)
    {
        var hasX = _x.TryIntersect(other._x, out var x);
        var hasY = _y.TryIntersect(other._y, out var y);
        var hasZ = _z.TryIntersect(other._z, out var z);
        var intersects = hasX && hasY && hasZ;
        result = intersects ? new(x, y, z) : Empty;
        return intersects;
    }

    /// <summary>The squared distance between opposite corners of the enclosing extent.</summary>
    public double MaximumDistanceSquaredTo(Bounds3d other) => Union(other).Size.LengthSquared;

    /// <summary>The distance between opposite corners of the enclosing extent.</summary>
    public double MaximumDistanceTo(Bounds3d other) => Math.Sqrt(MaximumDistanceSquaredTo(other));

    /// <summary>Gets the distance from a point to the farthest corner of this box.</summary>
    /// <param name="point">The finite point in the same coordinate system as the box.</param>
    /// <returns>The maximum distance, or positive infinity when its squared length overflows.</returns>
    /// <exception cref="ArgumentException">The query point is nonfinite.</exception>
    /// <exception cref="InvalidOperationException">This extent is empty, unbounded, or has nonfinite endpoints.</exception>
    public double MaximumDistanceToPoint(Point3d point)
    {
        // SolidCore geom/extent3d.rs::max_distance_to_point.
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        var min = Min;
        var max = Max;
        if (!IsValid || !IsBounded || !min.IsFinite || !max.IsFinite)
            throw new InvalidOperationException("A finite bounded box is required.");
        var gap = new Vector3d(Farthest(min.X, max.X, point.X), Farthest(min.Y, max.Y, point.Y), Farthest(min.Z, max.Z, point.Z));
        return Math.Sqrt(gap.LengthSquared);

        static double Farthest(double first, double second, double coordinate) =>
            Math.Max(Math.Abs(coordinate - first), Math.Abs(second - coordinate));
    }

    /// <summary>The sum of the squared gaps along the three axes.</summary>
    public double MinimumDistanceSquaredTo(Bounds3d other) =>
        new Vector3d(AxisGap(_x, other._x), AxisGap(_y, other._y), AxisGap(_z, other._z)).LengthSquared;

    /// <summary>The length obtained from the per-axis gaps between the extents.</summary>
    public double MinimumDistanceTo(Bounds3d other) => Math.Sqrt(MinimumDistanceSquaredTo(other));

    /// <summary>Whether at least one axis separates the extents beyond the supplied tolerance.</summary>
    public bool IsDisjointFrom(Bounds3d other, double tolerance = 0) =>
        _x.IsDisjointFrom(other._x, -tolerance) || _y.IsDisjointFrom(other._y, -tolerance) || _z.IsDisjointFrom(other._z, -tolerance);

    /// <summary>Whether the other extent contains all of the encoded endpoints to the supplied tolerance.</summary>
    public bool IsContainedBy(Bounds3d other, double tolerance = 0) =>
        _x.IsContainedBy(other._x, tolerance) && _y.IsContainedBy(other._y, tolerance) && _z.IsContainedBy(other._z, tolerance);

    /// <summary>Uses SMLib's scale-dependent tolerance to compare corresponding endpoints.</summary>
    public bool IsApproximatelyEqualTo(Bounds3d other) =>
        _x.IsApproximatelyEqualTo(other._x) && _y.IsApproximatelyEqualTo(other._y) && _z.IsApproximatelyEqualTo(other._z);

    /// <summary>Whether every axis length is zero within tolerance.</summary>
    public bool IsPointSized(double tolerance = EffectiveZero) =>
        !(Math.Abs(_x.Length) > tolerance || Math.Abs(_y.Length) > tolerance || Math.Abs(_z.Length) > tolerance);

    /// <summary>Whether the point belongs to the extent within an absolute per-axis tolerance.</summary>
    public bool Contains(Point3d point, double tolerance = 0) =>
        ContainsAxis(_x, point.X, tolerance) && ContainsAxis(_y, point.Y, tolerance) && ContainsAxis(_z, point.Z, tolerance);

    /// <summary>Whether the point belongs to the extent within tolerances proportional to the ordered axis lengths.</summary>
    public bool ContainsRelative(Point3d point, double relativeTolerance) =>
        X.ContainsRelative(point.X, relativeTolerance) && Y.ContainsRelative(point.Y, relativeTolerance) &&
        Z.ContainsRelative(point.Z, relativeTolerance);

    /// <summary>Whether at least one endpoint of a segment belongs to the extent.</summary>
    public bool ContainsEitherEndpoint(Point3d start, Point3d end, double tolerance = 0) =>
        Contains(start, tolerance) || Contains(end, tolerance);

    private Bounds3d WithAxis(int axis, ParameterInterval interval) => axis switch
    {
        0 => WithX(interval),
        1 => WithY(interval),
        _ => WithZ(interval),
    };

    private static bool IsAxisDefined(ParameterInterval axis) => axis.Min != Undefined && axis.Max != -Undefined;

    private static bool ContainsAxis(ParameterInterval axis, double value, double tolerance) =>
        !(value < axis.Min - tolerance || value > axis.Max + tolerance);

    private static double AxisGap(ParameterInterval first, ParameterInterval second) =>
        (first.Min > second.Max ? first.Min - second.Max : 0) + (first.Max < second.Min ? second.Min - first.Max : 0);
}
