// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts gap_to_plane, farthest_from_plane and surface searches in cad-geom/src/plane_geom.rs.

namespace TedToolkit.Geometry;

/// <summary>A perpendicular distance between a plane and an actual point of the measured shape.</summary>
/// <param name="Distance">The nonnegative distance in model units.</param>
/// <param name="PointOnPlane">The corresponding point on the infinite plane.</param>
/// <param name="PointOnShape">The measured point of the supplied shape.</param>
public readonly record struct PlaneDistanceWitness(double Distance, Point3d PointOnPlane, Point3d PointOnShape);

/// <summary>Measures distance from an infinite plane to bounded geometry.</summary>
public static class PlaneDistanceQueries
{
    private const int SearchIterations = 32;
    private const double Behind = 1e4;
    private const double LevelTolerance = 1e-6;
    private const double ContactTolerance = 1e-7;

    /// <summary>Finds the nearest point of the supplied triangles to the plane.</summary>
    /// <param name="plane">The reference plane. The normal is normalized for the measurement.</param>
    /// <param name="triangles">The triangles in measurement order. Degenerate triangles may represent segments or points.</param>
    /// <param name="gap">The distance and its two witnesses on success.</param>
    /// <returns>True for a finite, nonempty shape and a valid plane.</returns>
    /// <remarks>A triangle crossing the plane gives zero at its first crossing side. Separate triangles
    /// on opposite sides retain their respective distances. Equal nearest heights keep the first witness.</remarks>
    public static bool TryGetGap(Plane3d plane, ReadOnlySpan<Triangle3d> triangles, out PlaneDistanceWitness gap)
    {
        gap = default;
        if (triangles.IsEmpty || !TryReadPlane(plane, out plane))
            return false;

        var nearestHeight = double.PositiveInfinity;
        var nearest = default(Point3d);
        Point3d? crossing = null;
        foreach (var triangle in triangles)
        {
            var (a, b, c) = triangle;
            if (!TryReadHeight(plane, a, out var ha) || !TryReadHeight(plane, b, out var hb) ||
                !TryReadHeight(plane, c, out var hc))
                return false;
            Consider(a, ha);
            Consider(b, hb);
            Consider(c, hc);
            crossing ??= Crossing(a, ha, b, hb) ?? Crossing(b, hb, c, hc) ?? Crossing(c, hc, a, ha);
        }

        if (crossing is { } point)
        {
            if (!point.IsFinite)
                return false;
            gap = new(0, point, point);
            return true;
        }
        return TryMakeWitness(plane, nearest, nearestHeight, out gap);

        void Consider(Point3d point, double height)
        {
            if (Math.Abs(height) < Math.Abs(nearestHeight))
            {
                nearestHeight = height;
                nearest = point;
            }
        }
    }

    /// <summary>Finds the supplied point with the greatest perpendicular distance to the plane.</summary>
    /// <param name="plane">The reference plane. The normal is normalized for the measurement.</param>
    /// <param name="points">The shape points in measurement order.</param>
    /// <param name="farthest">The distance and its two witnesses on success.</param>
    /// <returns>True for a finite, nonempty shape and a valid plane.</returns>
    /// <remarks>Points on either side are eligible. Equal absolute heights keep the first point.</remarks>
    public static bool TryGetFarthest(Plane3d plane, ReadOnlySpan<Point3d> points, out PlaneDistanceWitness farthest)
    {
        farthest = default;
        if (points.IsEmpty || !TryReadPlane(plane, out plane))
            return false;

        var bestHeight = 0d;
        var best = points[0];
        for (var i = 0; i < points.Length; i++)
        {
            if (!TryReadHeight(plane, points[i], out var height))
                return false;
            if (i == 0 || Math.Abs(height) > Math.Abs(bestHeight))
            {
                bestHeight = height;
                best = points[i];
            }
        }
        return TryMakeWitness(plane, best, bestHeight, out farthest);
    }

    /// <summary>Gets the gap and occupied side of a connected shape from its signed level interval.</summary>
    /// <param name="levels">The finite minimum and maximum signed distances from the plane.</param>
    /// <returns>The gap and side (1 above the plane, -1 below, or 0 when the interval meets the plane).</returns>
    /// <exception cref="ArgumentOutOfRangeException">The levels are empty, reversed, or nonfinite.</exception>
    public static (double Distance, int Side) GetGapOfLevels(ParameterInterval levels)
    {
        if (!HasFiniteLevels(levels))
            throw new ArgumentOutOfRangeException(nameof(levels));
        if (levels.Min > 0)
            return (levels.Min, 1);
        if (levels.Max < 0)
            return (-levels.Max, -1);
        return (0, 0);
    }

    /// <summary>Finds a nearest surface witness for a connected shape with known signed levels.</summary>
    /// <param name="plane">The reference plane.</param>
    /// <param name="bounds">A finite box containing the connected shape in model coordinates.</param>
    /// <param name="levels">The shape's actual minimum and maximum signed distances from the plane.</param>
    /// <param name="closest">A query returning the shape's closest surface point to a given spatial point,
    /// or null when no point can be resolved.</param>
    /// <param name="gap">The gap and its witnesses on success.</param>
    /// <returns>True when a surface point at the nearest level is found or a crossing is located.</returns>
    /// <remarks>The bounded iterative search accepts nonzero levels within 10⁻⁶ model units and
    /// crossing witnesses within 10⁻⁷ model units. A level interval alone supplies no surface witness.</remarks>
    public static bool TryGetGap(Plane3d plane, Bounds3d bounds, ParameterInterval levels,
        Func<Point3d, Point3d?> closest, out PlaneDistanceWitness gap)
    {
        ArgumentNullException.ThrowIfNull(closest);
        gap = default;
        if (!TryReadPlane(plane, out plane) || !HasFiniteLevels(levels) || !HasFiniteBounds(bounds))
            return false;

        var (distance, side) = GetGapOfLevels(levels);
        if (side == 0)
        {
            if (!TryFindContact(plane, bounds, closest, out var contact))
                return false;
            gap = new(0, contact, contact);
            return true;
        }

        var toward = new Plane3d(plane.Origin, plane.Normal.Scale(side));
        if (!TryFindLowest(toward, bounds, distance, closest, out var shapePoint) ||
            !TryReadHeight(plane, shapePoint, out var height) ||
            Math.Abs(Math.Abs(height) - distance) > LevelTolerance ||
            !TryProject(plane, shapePoint, out var projected))
            return false;

        gap = new(distance, projected, shapePoint);
        return true;
    }

    /// <summary>Finds a farthest surface witness for a shape with known signed levels.</summary>
    /// <param name="plane">The reference plane.</param>
    /// <param name="bounds">A finite box containing the shape in model coordinates.</param>
    /// <param name="levels">The shape's actual minimum and maximum signed distances from the plane.</param>
    /// <param name="closest">A query returning the shape's closest surface point to a given spatial point,
    /// or null when no point can be resolved.</param>
    /// <param name="farthest">The distance and its witnesses on success.</param>
    /// <returns>True when a surface point at the farther signed level is located within 10⁻⁶ model units.</returns>
    /// <remarks>Equal absolute levels select the positive side.</remarks>
    public static bool TryGetFarthest(Plane3d plane, Bounds3d bounds, ParameterInterval levels,
        Func<Point3d, Point3d?> closest, out PlaneDistanceWitness farthest)
    {
        ArgumentNullException.ThrowIfNull(closest);
        farthest = default;
        if (!TryReadPlane(plane, out plane) || !HasFiniteLevels(levels) || !HasFiniteBounds(bounds))
            return false;

        var far = Math.Abs(levels.Max) >= Math.Abs(levels.Min) ? levels.Max : levels.Min;
        var atLevel = plane.Origin.Along(plane.Normal, far);
        if (!atLevel.IsFinite)
            return false;
        var toward = new Plane3d(atLevel, far < 0 ? plane.Normal : plane.Normal.Scale(-1));
        if (!TryFindLowest(toward, bounds, 0, closest, out var shapePoint) ||
            !TryReadHeight(plane, shapePoint, out var height) ||
            Math.Abs(Math.Abs(height) - Math.Abs(far)) > LevelTolerance)
            return false;
        return TryMakeWitness(plane, shapePoint, height, out farthest);
    }

    private static Point3d? Crossing(Point3d a, double ha, Point3d b, double hb)
    {
        if (!(ha < 0 && hb > 0 || ha > 0 && hb < 0))
            return null;
        var scale = Math.Max(Math.Abs(ha), Math.Abs(hb));
        var first = Math.Abs(ha) / scale;
        var fraction = first / (first + Math.Abs(hb) / scale);
        return new(double.Lerp(a.X, b.X, fraction), double.Lerp(a.Y, b.Y, fraction), double.Lerp(a.Z, b.Z, fraction));
    }

    private static bool TryFindContact(Plane3d plane, Bounds3d bounds, Func<Point3d, Point3d?> closest, out Point3d point)
    {
        point = default;
        foreach (var seed in Seeds(bounds))
        {
            if (!TryProject(plane, seed, out var from))
                continue;
            for (var i = 0; i < SearchIterations; i++)
            {
                if (closest(from) is not { } candidate || !TryReadHeight(plane, candidate, out var height))
                    break;
                if (Math.Abs(height) <= ContactTolerance)
                {
                    point = candidate;
                    return true;
                }
                if (!TryProject(plane, candidate, out from))
                    break;
            }
        }
        return false;
    }

    private static bool TryFindLowest(Plane3d plane, Bounds3d bounds, double level, Func<Point3d, Point3d?> closest,
        out Point3d point)
    {
        point = default;
        foreach (var seed in Seeds(bounds))
        {
            if (!TryBehind(plane, seed, out var query) || closest(query) is not { } start ||
                !TryReadHeight(plane, start, out var height))
                continue;
            var current = start;
            for (var i = 0; i < SearchIterations && height - level > 1e-9; i++)
            {
                if (!TryBehind(plane, current, out query) || closest(query) is not { } next ||
                    !TryReadHeight(plane, next, out var nextHeight) || nextHeight >= height)
                    break;
                current = next;
                height = nextHeight;
            }
            if (Math.Abs(height - level) <= LevelTolerance)
            {
                point = current;
                return true;
            }
        }
        return false;
    }

    private static Point3d[] Seeds(Bounds3d bounds)
    {
        var min = bounds.Min;
        var max = bounds.Max;
        return
        [
            bounds.Midpoint, min, max, new(max.X, min.Y, min.Z), new(min.X, max.Y, min.Z),
            new(min.X, min.Y, max.Z), new(max.X, max.Y, min.Z), new(max.X, min.Y, max.Z),
            new(min.X, max.Y, max.Z),
        ];
    }

    private static bool TryBehind(Plane3d plane, Point3d from, out Point3d point)
    {
        point = default;
        if (!TryProject(plane, from, out var projected))
            return false;
        point = projected.Along(plane.Normal, -Behind);
        return point.IsFinite;
    }

    internal static bool TryReadPlane(Plane3d plane, out Plane3d unitPlane)
    {
        unitPlane = default;
        if (!plane.Origin.IsFinite || !plane.Normal.TryNormalizeDirection(out var normal))
            return false;
        unitPlane = new(plane.Origin, normal);
        return true;
    }

    internal static bool HasFiniteLevels(ParameterInterval levels) =>
        !levels.IsInitial && double.IsFinite(levels.Min) && double.IsFinite(levels.Max) && levels.Min <= levels.Max;

    private static bool HasFiniteBounds(Bounds3d bounds) => bounds.IsValid && bounds.Min.IsFinite && bounds.Max.IsFinite;

    private static bool TryReadHeight(Plane3d plane, Point3d point, out double height)
    {
        height = default;
        if (!point.IsFinite)
            return false;
        try
        {
            height = plane.GetSignedDistanceTo(point);
            return double.IsFinite(height);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryProject(Plane3d plane, Point3d point, out Point3d projected)
    {
        projected = default;
        if (!point.IsFinite)
            return false;
        try
        {
            projected = plane.ProjectPoint(point);
            return projected.IsFinite;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryMakeWitness(Plane3d plane, Point3d point, double height, out PlaneDistanceWitness witness)
    {
        witness = default;
        if (!TryProject(plane, point, out var projected))
            return false;
        witness = new(Math.Abs(height), projected, point);
        return true;
    }
}
