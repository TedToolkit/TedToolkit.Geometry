// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/extended_levels.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Queries the untrimmed supports of analytic surfaces.</summary>
public static class AnalyticSurfaceQueries
{
    /// <summary>Finds the signed offsets where lines in the plane normal direction meet an untrimmed support.</summary>
    /// <param name="surface">The support. Cone intersections include both nappes.</param>
    /// <param name="axisU">The first plane axis.</param>
    /// <param name="axisV">The second plane axis. The normal points along <paramref name="axisU"/> crossed with this axis.</param>
    /// <param name="points">The line origins. Each offset is measured from its own origin.</param>
    /// <param name="levels">Finite intersection offsets, grouped in input order. A line lying in the support adds no offset.</param>
    /// <returns>True if the axes span a plane. A valid plane can produce an empty result.</returns>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="ArgumentException">The support has a zero or nonfinite direction.</exception>
    public static bool TryGetExtendedLevels(AnalyticSurfaceDefinition surface, Vector3d axisU, Vector3d axisV,
        ReadOnlySpan<Point3d> points, out ImmutableArray<double> levels)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!TryGetPlaneNormal(axisU, axisV, out var n))
        {
            levels = [];
            return false;
        }

        List<double> intersections = [];
        switch (surface)
        {
            case AnalyticSurfaceDefinition.Plane plane:
            {
                var normal = Unit(plane.Normal);
                var across = n.Dot(normal);
                if (across != 0)
                    foreach (var point in points)
                        intersections.Add(plane.Point.OffsetFrom(point).Dot(normal) / across);
                break;
            }
            case AnalyticSurfaceDefinition.Cylinder cylinder:
            {
                var axis = Unit(cylinder.Axis);
                var u = n.Subtract(axis.Scale(n.Dot(axis)));
                foreach (var point in points)
                {
                    var w = point.OffsetFrom(cylinder.Origin);
                    var v = w.Subtract(axis.Scale(w.Dot(axis)));
                    AddIntersectionRoots(u.Dot(u), u.Dot(v), v.Dot(v) - cylinder.Radius * cylinder.Radius, intersections);
                }
                break;
            }
            case AnalyticSurfaceDefinition.Cone cone:
            {
                var axis = Unit(cone.Axis);
                var cosine = Math.Cos(cone.HalfAngleRadians);
                var cosSquared = cosine * cosine;
                var normalAlongAxis = n.Dot(axis);
                foreach (var point in points)
                {
                    var w = point.OffsetFrom(cone.Apex);
                    var axisDistance = w.Dot(axis);
                    AddIntersectionRoots(normalAlongAxis * normalAlongAxis - cosSquared,
                        axisDistance * normalAlongAxis - cosSquared * w.Dot(n),
                        axisDistance * axisDistance - cosSquared * w.Dot(w), intersections);
                }
                break;
            }
            case AnalyticSurfaceDefinition.Sphere sphere:
                foreach (var point in points)
                {
                    var w = point.OffsetFrom(sphere.Center);
                    AddIntersectionRoots(1, w.Dot(n), w.Dot(w) - sphere.Radius * sphere.Radius, intersections);
                }
                break;
            case AnalyticSurfaceDefinition.Torus torus:
            {
                var axis = Unit(torus.Axis);
                foreach (var point in points)
                    AddTorusRoots(point.OffsetFrom(torus.Center), n, axis, torus.MajorRadius, torus.MinorRadius, intersections);
                break;
            }
        }

        intersections.RemoveAll(static t => !double.IsFinite(t));
        levels = [.. intersections];
        return true;

        static Vector3d Unit(Vector3d direction) => direction.TryNormalizeDirection(out var unit) ? unit :
            throw new ArgumentException("The analytic support needs a finite nonzero direction.", nameof(surface));
    }

    /// <summary>Gets the levels of the bounding sphere of a torus when the torus axis is unknown.</summary>
    /// <param name="center">The torus center.</param>
    /// <param name="majorRadius">The radius of the centerline circle.</param>
    /// <param name="minorRadius">The radius of the tube.</param>
    /// <param name="planeOrigin">The reference point for the signed offsets.</param>
    /// <param name="axisU">The first plane axis.</param>
    /// <param name="axisV">The second plane axis.</param>
    /// <param name="levels">The finite bounding sphere levels along the plane normal.</param>
    /// <returns>True if the axes span a plane.</returns>
    public static bool TryGetTorusEnvelopeLevels(Point3d center, double majorRadius, double minorRadius,
        Point3d planeOrigin, Vector3d axisU, Vector3d axisV, out ImmutableArray<double> levels)
    {
        if (!TryGetPlaneNormal(axisU, axisV, out var normal))
        {
            levels = [];
            return false;
        }
        var height = center.OffsetFrom(planeOrigin).Dot(normal);
        double[] bounds = [height - majorRadius - minorRadius, height + majorRadius + minorRadius];
        levels = [.. bounds.Where(double.IsFinite)];
        return true;
    }

    private static bool TryGetPlaneNormal(Vector3d axisU, Vector3d axisV, out Vector3d normal)
    {
        var cross = axisU.Cross(axisV);
        var squared = cross.LengthSquared;
        normal = default;
        if (!cross.IsFinite || !double.IsFinite(squared) || squared < 1e-24)
            return false;
        normal = Math.Abs(squared - 1) > 1e-24 ? cross.Divide(Math.Sqrt(squared)) : cross;
        return true;
    }

    private static void AddIntersectionRoots(double a, double b, double c, List<double> roots)
    {
        // Only the leading coefficient is dimensionless. Its threshold is independent of distances in the model.
        if (Math.Abs(a) <= 16 * 2.220446049250313e-16)
        {
            if (b != 0)
                roots.Add(-c / (2 * b));
            return;
        }
        var discriminant = b * b - a * c;
        if (discriminant >= 0)
        {
            var q = -(b + Math.CopySign(Math.Sqrt(discriminant), b));
            if (q == 0)
                roots.Add(0);
            else
            {
                roots.Add(q / a);
                roots.Add(c / q);
            }
        }
    }

    private static void AddTorusRoots(Vector3d w, Vector3d n, Vector3d axis, double major, double minor, List<double> roots)
    {
        var s = w.Dot(n);
        var p = w.Dot(axis);
        var m = n.Dot(axis);
        var a0 = w.Dot(w) + major * major - minor * minor;
        var r4 = 4 * major * major;
        roots.AddRange(FindTorusPolynomialRoots(
            [a0 * a0 - r4 * (w.Dot(w) - p * p), 4 * s * a0 - 2 * r4 * (s - p * m),
                4 * s * s + 2 * a0 - r4 * (1 - m * m), 4 * s, 1]));
    }

    private static List<double> FindTorusPolynomialRoots(ReadOnlySpan<double> coefficients)
    {
        var top = 0d;
        foreach (var coefficient in coefficients)
        {
            if (!double.IsFinite(coefficient))
                return [];
            top = Math.Max(top, Math.Abs(coefficient));
        }
        while (coefficients.Length > 0 && Math.Abs(coefficients[^1]) <= 1e-14 * top)
            coefficients = coefficients[..^1];

        if (coefficients.Length <= 1)
            return [];
        if (coefficients.Length == 2)
            return [-coefficients[0] / coefficients[1]];
        if (coefficients.Length == 3)
        {
            var (c, b, a) = (coefficients[0], coefficients[1], coefficients[2]);
            var disc = b * b - 4 * a * c;
            if (disc < -1e-14 * b * b)
                return [];
            var q = -.5 * (b + Math.CopySign(Math.Sqrt(Math.Max(0, disc)), b));
            return q == 0 ? [0] : SortedUnique([q / a, c / q], 1e-12);
        }

        Span<double> derivative = stackalloc double[4];
        for (var i = 1; i < coefficients.Length; i++)
            derivative[i - 1] = i * coefficients[i];
        var stationary = FindTorusPolynomialRoots(derivative[..(coefficients.Length - 1)]);
        var lead = coefficients[^1];
        var extent = 0d;
        foreach (var coefficient in coefficients[..^1])
            extent = Math.Max(extent, Math.Abs(coefficient / lead));
        var bound = 1 + extent;

        // Critical points partition the trace into monotone intervals. Their own values detect tangent contacts.
        List<double> roots = [];
        List<double> edges = [-bound];
        foreach (var root in stationary)
        {
            if (Math.Abs(root) < bound)
                edges.Add(root);
            var (value, magnitude) = Evaluate(coefficients, root);
            if (Math.Abs(value) <= 1e-12 * magnitude)
                roots.Add(root);
        }
        edges.Add(bound);
        for (var i = 1; i < edges.Count; i++)
        {
            var lo = edges[i - 1];
            var hi = edges[i];
            var flo = Evaluate(coefficients, lo).Value;
            var fhi = Evaluate(coefficients, hi).Value;
            if (flo == 0 || fhi == 0 || (flo < 0) == (fhi < 0))
                continue;
            for (var iteration = 0; iteration < 200; iteration++)
            {
                var mid = .5 * (lo + hi);
                if (mid == lo || mid == hi)
                    break;
                if ((Evaluate(coefficients, mid).Value < 0) == (flo < 0))
                    lo = mid;
                else
                    hi = mid;
            }
            roots.Add(.5 * (lo + hi));
        }
        return SortedUnique(roots, 1e-9);

        static (double Value, double Magnitude) Evaluate(ReadOnlySpan<double> c, double t)
        {
            var value = 0d;
            var magnitude = 0d;
            for (var i = c.Length - 1; i >= 0; i--)
            {
                value = value * t + c[i];
                magnitude = magnitude * Math.Abs(t) + Math.Abs(c[i]);
            }
            return (value, magnitude);
        }

        static List<double> SortedUnique(List<double> values, double tolerance)
        {
            values.Sort();
            var count = 1;
            for (var i = 1; i < values.Count; i++)
                if (Math.Abs(values[i] - values[count - 1]) > tolerance * (1 + Math.Abs(values[i])))
                    values[count++] = values[i];
            if (count < values.Count)
                values.RemoveRange(count, values.Count - count);
            return values;
        }
    }
}
