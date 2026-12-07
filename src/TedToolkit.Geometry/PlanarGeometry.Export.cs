// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/export_geometry.rs.

namespace TedToolkit.Geometry;

public static partial class PlanarGeometry
{
    /// <summary>Encloses an entire circular support with outward-rounded endpoints.</summary>
    /// <param name="circle">The finite center and positive finite radius.</param>
    /// <param name="bounds">The enclosing bounds on success.</param>
    /// <returns>True if the outward bounds are finite.</returns>
    public static bool TryGetCircleExportBounds(ProfileCircle circle, out Bounds2d bounds)
    {
        bounds = default;
        return circle.Radius is > 0 and < double.PositiveInfinity && IsFinite(circle.Center) &&
            TryReadOutwardBounds(circle.Center, circle.Radius, circle.Radius, out bounds);
    }

    /// <summary>Encloses the full supporting ellipse of an arc with outward-rounded L1 axis bounds.</summary>
    /// <param name="arc">The finite ellipse support and its two finite arc parameters.</param>
    /// <param name="bounds">The enclosing bounds on success.</param>
    /// <returns>True if the support is valid and its outward bounds are finite.</returns>
    public static bool TryGetEllipseExportBounds(ProfileEllipseArc arc, out Bounds2d bounds)
    {
        bounds = default;
        var (center, major, ratio) = arc.Ellipse;
        if (!IsFinite(center) || !IsFinite(major) || major == default || !(ratio is > 0 and <= 1) ||
            !double.IsFinite(arc.StartAngleRadians) || !double.IsFinite(arc.EndAngleRadians))
            return false;
        var x = Math.BitIncrement(Math.Abs(major.X) + Math.BitIncrement(ratio * Math.Abs(major.Y)));
        var y = Math.BitIncrement(Math.Abs(major.Y) + Math.BitIncrement(ratio * Math.Abs(major.X)));
        return TryReadOutwardBounds(center, x, y, out bounds);
    }

    /// <summary>Reads the enclosure of the original stored coordinates.</summary>
    /// <param name="points">A nonempty sequence of finite points.</param>
    /// <param name="bounds">The bounds on success.</param>
    /// <returns>True if the source has at least one point and all points are finite.</returns>
    public static bool TryGetPointExportBounds(ReadOnlySpan<Point2d> points, out Bounds2d bounds)
    {
        bounds = default;
        if (points.IsEmpty || !IsFinite(points[0]))
            return false;
        var min = points[0];
        var max = min;
        foreach (var p in points[1..])
        {
            if (!IsFinite(p))
                return false;
            min = new(Math.Min(min.X, p.X), Math.Min(min.Y, p.Y));
            max = new(Math.Max(max.X, p.X), Math.Max(max.Y, p.Y));
        }
        bounds = new(min, max);
        return true;
    }

    /// <summary>Encloses two already validated export boxes.</summary>
    public static Bounds2d UnionExportBounds(Bounds2d first, Bounds2d second) =>
        new(Math.Min(first.Min.X, second.Min.X), Math.Min(first.Min.Y, second.Min.Y),
            Math.Max(first.Max.X, second.Max.X), Math.Max(first.Max.Y, second.Max.Y));

    /// <summary>Uses a fused multiply-add per component to transform a finite source point.</summary>
    /// <returns>True if the input point and transformed coordinates are finite.</returns>
    public static bool TryTransformExportPoint(Point2d point, double scale, Vector2d translation, out Point2d result)
    {
        result = TransformSourceAnchor(point, scale, translation);
        if (IsFinite(point) && IsFinite(result))
            return true;
        result = default;
        return false;
    }

    /// <summary>Scales a length whose resulting value must be finite and positive.</summary>
    public static bool TryScaleExportLength(double value, double scale, out double length)
    {
        length = value * scale;
        if (length is > 0 and < double.PositiveInfinity)
            return true;
        length = 0;
        return false;
    }

    /// <summary>Scales an axis with one multiplication per component.</summary>
    /// <returns>True if both resulting components are finite.</returns>
    public static bool TryScaleExportAxis(Vector2d axis, double scale, out Vector2d result)
    {
        result = axis * scale;
        if (IsFinite(result))
            return true;
        result = default;
        return false;
    }

    /// <summary>Checks that a degree-valued arc can be sampled with finite fields and span.</summary>
    public static bool AreExportArcFieldsFinite(double startDegrees, double endDegrees) =>
        IsFiniteExportSpan(startDegrees, endDegrees) && AreFiniteExportDegrees(startDegrees) && AreFiniteExportDegrees(endDegrees);

    /// <summary>Checks whether an axis has a finite nonzero Euclidean length.</summary>
    public static bool HasFiniteExportAxis(Vector2d axis) => double.Hypot(axis.X, axis.Y) is > 0 and < double.PositiveInfinity;

    /// <summary>Checks that the difference of two parameters is finite.</summary>
    public static bool IsFiniteExportSpan(double start, double end) => double.IsFinite(end - start);

    /// <summary>Checks whether a degree value has a finite radian representation.</summary>
    public static bool AreFiniteExportDegrees(double degrees) =>
        double.IsFinite(degrees) && double.IsFinite(degrees * (Math.PI / 180));

    /// <summary>Checks whether a degree-valued span remains distinct modulo one turn.</summary>
    public static bool HaveDistinctExportDegrees(double start, double end) =>
        IsFiniteExportSpan(start, end) && PositiveRemainder(end - start, 360) != 0;

    internal static double PositiveRemainder(double value, double period)
    {
        var rest = value % period;
        return rest < 0 ? rest + period : rest;
    }

    internal static bool HasFiniteCircleSupport(Point2d c, double r) => IsFinite(c) &&
        r is > 0 and < double.PositiveInfinity && double.IsFinite(c.X - r) && double.IsFinite(c.X + r) &&
        double.IsFinite(c.Y - r) && double.IsFinite(c.Y + r);

    private static bool TryReadOutwardBounds(Point2d center, double x, double y, out Bounds2d bounds)
    {
        bounds = default;
        var min = new Point2d(Math.BitDecrement(center.X - x), Math.BitDecrement(center.Y - y));
        var max = new Point2d(Math.BitIncrement(center.X + x), Math.BitIncrement(center.Y + y));
        if (!IsFinite(min) || !IsFinite(max))
            return false;
        bounds = new(min, max);
        return true;
    }

    private static bool IsFinite(Vector2d v) => double.IsFinite(v.X) && double.IsFinite(v.Y);
}
