// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts source lines and sampled path joins in SolidCore's faceted_exchange/decode_geometry.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A planar source line with a signed distance per unit of parameter.</summary>
public readonly struct FacetParametricLine2d
{
    private readonly Point2d _origin;
    private readonly Vector2d _direction;
    private readonly double _distancePerParameter;

    private FacetParametricLine2d(Point2d origin, Vector2d direction, double distancePerParameter) =>
        (_origin, _direction, _distancePerParameter) = (origin, direction, distancePerParameter);

    /// <summary>Creates a source line when its direction can be normalized.</summary>
    /// <param name="origin">The position at parameter zero.</param>
    /// <param name="direction">The direction whose length is normalized.</param>
    /// <param name="distancePerParameter">The signed distance advanced per unit of parameter.</param>
    /// <param name="line">The parametric line on success.</param>
    public static bool TryCreate(Point2d origin, Vector2d direction, double distancePerParameter, out FacetParametricLine2d line)
    {
        line = default;
        var length = double.Hypot(direction.X, direction.Y);
        if (!(length > 1e-12 && double.IsFinite(length)))
            return false;
        line = new(origin, new Vector2d(direction.X / length, direction.Y / length), distancePerParameter);
        return true;
    }

    /// <summary>Evaluates the source line at the supplied parameter.</summary>
    public Point2d Evaluate(double parameter) => _origin.Along(_direction, parameter * _distancePerParameter);
}

/// <summary>A spatial source line with a signed distance per unit of parameter.</summary>
public readonly struct FacetParametricLine3d
{
    private readonly Point3d _origin;
    private readonly Vector3d _direction;
    private readonly double _distancePerParameter;

    private FacetParametricLine3d(Point3d origin, Vector3d direction, double distancePerParameter) =>
        (_origin, _direction, _distancePerParameter) = (origin, direction, distancePerParameter);

    /// <summary>Creates a source line when its direction can be normalized.</summary>
    /// <inheritdoc cref="FacetParametricLine2d.TryCreate" path="/param"/>
    public static bool TryCreate(Point3d origin, Vector3d direction, double distancePerParameter, out FacetParametricLine3d line)
    {
        line = default;
        if (FacetCircularSampling.Unit(direction) is not { } unit)
            return false;
        line = new(origin, unit, distancePerParameter);
        return true;
    }

    /// <summary>Evaluates the source line at the supplied parameter.</summary>
    public Point3d Evaluate(double parameter) => _origin.Along(_direction, parameter * _distancePerParameter);
}

/// <summary>Joins or normalizes sampled source point chains.</summary>
public static class FacetSampledPaths
{
    private const double EndpointTolerance = 1e-6;

    /// <summary>Appends a planar sampled piece, omitting its first point if it repeats the chain endpoint.</summary>
    public static ImmutableArray<Point2d> Append(ReadOnlySpan<Point2d> chain, ReadOnlySpan<Point2d> piece) =>
        [.. chain, .. (!chain.IsEmpty && !piece.IsEmpty && Near(chain[^1].OffsetFrom(piece[0])) ? piece[1..] : piece)];

    /// <summary>Appends a spatial sampled piece, omitting its first point if it repeats the chain endpoint.</summary>
    public static ImmutableArray<Point3d> Append(ReadOnlySpan<Point3d> chain, ReadOnlySpan<Point3d> piece) =>
        [.. chain, .. (!chain.IsEmpty && !piece.IsEmpty && chain[^1].OffsetFrom(piece[0]).MaximumMagnitude < EndpointTolerance
            ? piece[1..] : piece)];

    /// <summary>Removes a repeated closing point and reports whether at least three planar points remain.</summary>
    public static bool TryOpenRing(ReadOnlySpan<Point2d> points, out ImmutableArray<Point2d> ring)
    {
        if (points.Length > 1 && Near(points[0].OffsetFrom(points[^1])))
            points = points[..^1];
        ring = points.Length >= 3 ? [.. points] : [];
        return points.Length >= 3;
    }

    private static bool Near(Vector2d difference) =>
        Math.Abs(difference.X) < EndpointTolerance && Math.Abs(difference.Y) < EndpointTolerance;
}
