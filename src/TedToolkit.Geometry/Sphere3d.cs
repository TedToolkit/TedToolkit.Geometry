// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the sphere construction and enclosure routines in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A sphere in three-dimensional space. A radius of zero represents a point.</summary>
/// <param name="Center">The center of the sphere.</param>
/// <param name="Radius">The nonnegative radius of the sphere.</param>
public readonly partial record struct Sphere3d(Point3d Center, double Radius)
{
    private const double Roundoff = 2.220446049250313e-16;

    /// <summary>Tests whether a point is on or inside the sphere with an optional nonnegative radial tolerance.</summary>
    public bool Contains(Point3d point, double tolerance = 0) =>
        Center.IsFinite && point.IsFinite && double.IsFinite(Radius) && Radius >= 0 &&
        double.IsFinite(tolerance) && tolerance >= 0 && point.OffsetFrom(Center).Length <= Radius + tolerance;

    /// <summary>Constructs the sphere passing through four noncoplanar points.</summary>
    /// <returns>False for non-finite inputs, numerical degeneracy, or an unrepresentable sphere.</returns>
    public static bool TryCreateThroughPoints(
        Point3d first, Point3d second, Point3d third, Point3d fourth, out Sphere3d sphere)
    {
        sphere = default;
        if (!TryGetScale([first, second, third, fourth], out var origin, out var scale) || scale == 0)
            return false;

        var a = Normalize(first, origin, scale);
        var b = Normalize(second, origin, scale);
        var c = Normalize(third, origin, scale);
        var d = Normalize(fourth, origin, scale);
        if (!TryGetCircumcenter(a, b, c, d, out var localCenter))
            return false;

        var center = origin.Along(localCenter.OffsetFrom(default), scale);
        var radius = first.OffsetFrom(center).Length;
        if (!center.IsFinite || !double.IsFinite(radius))
            return false;

        sphere = new(center, radius);
        return true;
    }

    private static bool TryGetCircumcenter(
        Point3d first, Point3d second, Point3d third, Point3d fourth, out Point3d center)
    {
        var u = second.OffsetFrom(first);
        var v = third.OffsetFrom(first);
        var w = fourth.OffsetFrom(first);
        var cross = v.Cross(w);
        var determinant = u.Dot(cross);
        if (Math.Abs(determinant) <= 8 * Roundoff * u.Length * v.Length * w.Length)
        {
            center = default;
            return false;
        }

        // Solve the three perpendicular-bisector equations relative to the first point.
        var offset = cross.Scale(u.LengthSquared)
            .Add(w.Cross(u).Scale(v.LengthSquared))
            .Add(u.Cross(v).Scale(w.LengthSquared))
            .Divide(2 * determinant);
        center = first.Along(offset, 1);
        return center.IsFinite;
    }

    private static bool TryGetScale(ReadOnlySpan<Point3d> points, out Point3d origin, out double scale)
    {
        origin = default;
        scale = 0;
        var bounds = new Bounds3d(points[0]);
        foreach (var point in points)
        {
            if (!point.IsFinite)
                return false;
            bounds = bounds.Include(point);
        }

        origin = bounds.Min.Midpoint(bounds.Max);
        scale = Math.Max(bounds.Min.OffsetFrom(origin).MaximumMagnitude, bounds.Max.OffsetFrom(origin).MaximumMagnitude);
        return double.IsFinite(scale);
    }

    private static Point3d Normalize(Point3d point, Point3d origin, double scale) =>
        point.OffsetFrom(origin).Divide(scale).AsPoint();
}
