// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmExtent2d.h and SmExtent2d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>
/// An immutable double-precision axis-aligned extent in the plane, often used as a surface
/// parameter domain. The default value is the initial, empty extent.
/// </summary>
public readonly partial record struct Bounds2d
{
    private const double EffectiveZero = 1e-12;
    private const double Undefined = 1.23456e-61;
    private readonly ParameterInterval _u;
    private readonly ParameterInterval _v;

    /// <summary>Creates bounds from the encoded endpoints of two intervals in the supplied order.</summary>
    public Bounds2d(ParameterInterval u, ParameterInterval v)
    {
        _u = u;
        _v = v;
    }

    /// <summary>Creates bounds by ordering the coordinates of two points along each axis.</summary>
    public Bounds2d(Point2d first, Point2d second)
        : this(new ParameterInterval(first.X, second.X), new ParameterInterval(first.Y, second.Y))
    {
    }

    /// <summary>Creates bounds whose corners both equal the supplied point.</summary>
    public Bounds2d(Point2d point) : this(point, point) { }

    /// <summary>Creates bounds from the encoded corners in the supplied order.</summary>
    public Bounds2d(double uMin, double vMin, double uMax, double vMax)
        : this(ParameterInterval.FromEndpoints(uMin, uMax), ParameterInterval.FromEndpoints(vMin, vMax))
    {
    }

    /// <summary>The initial extent used before any point has been included.</summary>
    public static Bounds2d Empty => default;

    /// <summary>The extent with all sides represented by SMLib's unbounded encodings.</summary>
    public static Bounds2d Unbounded => new(ParameterInterval.Unbounded, ParameterInterval.Unbounded);

    /// <summary>The encoded minimum corner.</summary>
    public Point2d Min => new(_u.Min, _v.Min);

    /// <summary>The encoded maximum corner.</summary>
    public Point2d Max => new(_u.Max, _v.Max);

    /// <summary>The arithmetic midpoint of the encoded corners.</summary>
    public Point2d Midpoint => new(_u.Midpoint, _v.Midpoint);

    /// <summary>The ordered interval along the first coordinate axis.</summary>
    public ParameterInterval U => _u.Ordered();

    /// <summary>The ordered interval along the second coordinate axis.</summary>
    public ParameterInterval V => _v.Ordered();

    /// <summary>The signed length along the first coordinate axis.</summary>
    public double Width => _u.Length;

    /// <summary>The signed length along the second coordinate axis.</summary>
    public double Height => _v.Length;

    /// <summary>The signed lengths along both axes.</summary>
    public Vector2d Size => new(Width, Height);

    /// <summary>The smaller of the two signed lengths.</summary>
    public double MinimumLength => Math.Min(Width, Height);

    /// <summary>The larger of the two signed lengths.</summary>
    public double MaximumLength => Math.Max(Width, Height);

    /// <summary>The largest absolute coordinate of either encoded corner.</summary>
    public double MaximumMagnitude => Math.Max(_u.MaximumMagnitude, _v.MaximumMagnitude);

    /// <summary>Whether both axes use the native initial encoding.</summary>
    public bool IsInitial => _u.IsInitial && _v.IsInitial;

    /// <summary>Whether any encoded minimum exceeds its corresponding maximum.</summary>
    public bool HasNegativeArea => _u.HasNegativeLength || _v.HasNegativeLength;

    /// <summary>Whether both maximum coordinates are at least their corresponding minima.</summary>
    public bool IsValid => _u.Min <= _u.Max && _v.Min <= _v.Max;

    /// <summary>Whether the endpoints avoid the native undefined encodings.</summary>
    public bool IsDefined => _u.Min != Undefined && _v.Min != Undefined && _u.Max != -Undefined && _v.Max != -Undefined;

    /// <summary>Which edges denote unbounded limits along the two axes.</summary>
    public (IntervalBoundaryKind U, IntervalBoundaryKind V) BoundaryKinds => (_u.BoundaryKind, _v.BoundaryKind);

    /// <summary>Whether all four edges are bounded.</summary>
    public bool IsBounded => _u.IsBounded && _v.IsBounded;

    /// <summary>Whether at least one edge is bounded.</summary>
    public bool HasBounds => _u.HasBounds || _v.HasBounds;

    /// <summary>Expands the extent to include a point.</summary>
    public Bounds2d Include(Point2d point) => new(_u.Include(point.X), _v.Include(point.Y));

    /// <summary>Replaces both corners if their coordinates are ordered, or retains this value on failure.</summary>
    public bool TryWithBounds(Point2d min, Point2d max, out Bounds2d result)
    {
        var valid = !(min.X > max.X || min.Y > max.Y);
        result = valid ? new(min.X, min.Y, max.X, max.Y) : this;
        return valid;
    }

    /// <summary>Replaces the first encoded axis interval.</summary>
    public Bounds2d WithU(ParameterInterval interval) => new(interval, _v);

    /// <summary>Replaces the second encoded axis interval.</summary>
    public Bounds2d WithV(ParameterInterval interval) => new(_u, interval);

    /// <summary>Replaces the first minimum if it does not exceed the first maximum.</summary>
    public bool TryWithUMinimum(double value, out Bounds2d result)
    {
        var valid = _u.TryWithMinimum(value, out var interval);
        result = WithU(interval);
        return valid;
    }

    /// <summary>Replaces the first maximum if it is not below the first minimum.</summary>
    public bool TryWithUMaximum(double value, out Bounds2d result)
    {
        var valid = _u.TryWithMaximum(value, out var interval);
        result = WithU(interval);
        return valid;
    }

    /// <summary>Replaces the second minimum if it does not exceed the second maximum.</summary>
    public bool TryWithVMinimum(double value, out Bounds2d result)
    {
        var valid = _v.TryWithMinimum(value, out var interval);
        result = WithV(interval);
        return valid;
    }

    /// <summary>Replaces the second maximum if it is not below the second minimum.</summary>
    public bool TryWithVMaximum(double value, out Bounds2d result)
    {
        var valid = _v.TryWithMaximum(value, out var interval);
        result = WithV(interval);
        return valid;
    }

    /// <summary>Swaps the two coordinate axes.</summary>
    public Bounds2d Transpose() => new(_v, _u);

    /// <summary>Moves each bounded edge outward by a signed distance.</summary>
    public Bounds2d Expand(double distance) => new(_u.Expand(distance), _v.Expand(distance));

    /// <summary>Moves bounded edges outward by signed distances along each axis.</summary>
    public Bounds2d Expand(Vector2d distance) => new(_u.Expand(distance.X), _v.Expand(distance.Y));

    /// <summary>Expands each axis by its signed length multiplied by a factor.</summary>
    public Bounds2d ExpandRelative(double factor) => new(_u.ExpandRelative(factor), _v.ExpandRelative(factor));

    /// <summary>Scales bounded coordinates about the origin, retaining their encoded order.</summary>
    /// <param name="uFactor">The first-axis factor and, by default, the second-axis factor.</param>
    /// <param name="vFactor">An optional independent second-axis factor.</param>
    public Bounds2d Scale(double uFactor, double? vFactor = null) =>
        new(_u.ScaleUnordered(uFactor), _v.ScaleUnordered(vFactor ?? uFactor));

    /// <summary>Returns the axis-aligned enclosure of both extents.</summary>
    public Bounds2d Union(Bounds2d other) => new(_u.Union(other._u), _v.Union(other._v));

    /// <summary>Finds the common extent, or returns the initial extent if the operands are disjoint.</summary>
    public bool TryIntersect(Bounds2d other, out Bounds2d result)
    {
        var uIntersects = _u.TryIntersect(other._u, out var u);
        var vIntersects = _v.TryIntersect(other._v, out var v);
        var intersects = uIntersects && vIntersects;
        result = intersects ? new(u, v) : Empty;
        return intersects;
    }

    /// <summary>Returns the squared length of the enclosing rectangle's diagonal.</summary>
    public double MaximumDistanceSquaredTo(Bounds2d other) => Union(other).Size.LengthSquared;

    /// <summary>Returns the length of the enclosing rectangle's diagonal.</summary>
    public double MaximumDistanceTo(Bounds2d other) => Math.Sqrt(MaximumDistanceSquaredTo(other));

    /// <summary>Returns the squared Euclidean distance between the intervals on both axes.</summary>
    public double MinimumDistanceSquaredTo(Bounds2d other) =>
        new Vector2d(_u.MinimumDistanceTo(other._u), _v.MinimumDistanceTo(other._v)).LengthSquared;

    /// <summary>Returns the Euclidean distance between the closest parts of the extents.</summary>
    public double MinimumDistanceTo(Bounds2d other) => Math.Sqrt(MinimumDistanceSquaredTo(other));

    /// <summary>Returns the largest absolute difference between corresponding edges.</summary>
    public double MaximumBoundaryDistanceTo(Bounds2d other) =>
        Math.Max(MaximumEndpointDifference(_u, other._u), MaximumEndpointDifference(_v, other._v));

    /// <summary>Whether an axis separates the extents by more than the supplied tolerance.</summary>
    public bool IsDisjointFrom(Bounds2d other, double tolerance = 0) =>
        _u.IsDisjointFrom(other._u, -tolerance) || _v.IsDisjointFrom(other._v, -tolerance);

    /// <summary>Compares corresponding edges with an absolute tolerance.</summary>
    public bool HasSameBounds(Bounds2d other, double tolerance = 0) =>
        _u.HasSameBounds(other._u, tolerance) && _v.HasSameBounds(other._v, tolerance);

    /// <summary>Compares corresponding edges with the scale-dependent native tolerances.</summary>
    public bool IsApproximatelyEqualTo(Bounds2d other) =>
        _u.IsApproximatelyEqualTo(other._u) && _v.IsApproximatelyEqualTo(other._v);

    /// <summary>Whether at least one signed length is at most the tolerance.</summary>
    public bool IsDegenerate(double tolerance = 0) =>
        _u.Min >= _u.Max - tolerance || _v.Min >= _v.Max - tolerance;

    /// <summary>Whether both axis lengths are zero within tolerance.</summary>
    public bool IsPoint(double tolerance = EffectiveZero) =>
        Math.Abs(Width) <= tolerance && Math.Abs(Height) <= tolerance;

    /// <summary>Whether exactly one axis length is zero within tolerance.</summary>
    public bool IsLine(double tolerance = EffectiveZero) =>
        (Math.Abs(Width) <= tolerance) != (Math.Abs(Height) <= tolerance);

    /// <summary>Whether all edges are contained by the supplied extent within tolerance.</summary>
    public bool IsContainedBy(Bounds2d other, double tolerance = 0) =>
        _u.IsContainedBy(other._u, tolerance) && _v.IsContainedBy(other._v, tolerance);

    /// <summary>Whether the point is within both axis intervals to an absolute tolerance.</summary>
    public bool Contains(Point2d point, double tolerance = 0) =>
        !(point.X + tolerance < _u.Min || point.X - tolerance > _u.Max ||
          point.Y + tolerance < _v.Min || point.Y - tolerance > _v.Max);

    /// <summary>
    /// Checks absolute containment and gives the distance using only axes on which the
    /// point is outside the tolerance. Each contributing distance uses the original edge.
    /// </summary>
    public bool Contains(Point2d point, out double outsideDistance, double tolerance = 0)
    {
        var x = OutsideDistance(_u, point.X, tolerance);
        var y = OutsideDistance(_v, point.Y, tolerance);
        outsideDistance = Math.Sqrt(x * x + y * y);
        return Contains(point, tolerance);
    }

    /// <summary>Whether the point is within a tolerance proportional to each axis length.</summary>
    public bool ContainsRelative(Point2d point, double relativeTolerance) =>
        U.ContainsRelative(point.X, relativeTolerance) && V.ContainsRelative(point.Y, relativeTolerance);

    private static double MaximumEndpointDifference(ParameterInterval first, ParameterInterval second) =>
        Math.Max(Math.Abs(first.Min - second.Min), Math.Abs(first.Max - second.Max));

    private static double OutsideDistance(ParameterInterval interval, double value, double tolerance) =>
        value + tolerance < interval.Min ? interval.Min - value
        : value - tolerance > interval.Max ? value - interval.Max
        : 0;
}
