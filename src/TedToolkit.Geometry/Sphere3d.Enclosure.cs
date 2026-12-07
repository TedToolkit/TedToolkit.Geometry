// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the support-point approach documented by SmGeomUtility.cpp, USD BRep v1.0.2.

using System.Numerics;

namespace TedToolkit.Geometry;

public readonly partial record struct Sphere3d
{
    /// <summary>Finds the smallest enclosing sphere of a nonempty collection of finite points.</summary>
    /// <param name="points">The points to enclose.</param>
    /// <param name="supportIndices">A destination with room for four zero-based indices of boundary points.</param>
    /// <param name="sphere">The enclosing sphere on success.</param>
    /// <param name="supportCount">The number of written support indices, from one through four on success.</param>
    /// <returns>False if the input is empty, the destination is short, or a finite enclosure cannot be computed.</returns>
    /// <remarks>The support can vary with point order. Failure leaves the destination untouched.</remarks>
    public static bool TryCreateEnclosing(ReadOnlySpan<Point3d> points, Span<int> supportIndices,
        out Sphere3d sphere, out int supportCount)
    {
        sphere = default;
        supportCount = 0;
        if (points.IsEmpty || supportIndices.Length < 4 || !TryGetScale(points, out var origin, out var scale))
            return false;

        if (scale == 0)
        {
            sphere = new(points[0], 0);
            supportIndices[0] = 0;
            supportCount = 1;
            return true;
        }

        Span<int> indices = stackalloc int[5];
        indices[0] = 0;
        var count = 1;
        var current = new Sphere3d(Normalize(points[0], origin, scale), 0);

        // Each restart encloses the old support and a point outside its sphere.
        // The exact minimum radius increases, with finitely many support sets.
        for (var i = 1; i < points.Length; i++)
        {
            var sample = Normalize(points[i], origin, scale);
            if (current.ContainsLocally(sample))
                continue;

            indices[count] = i;
            if (!TryExpand(points, origin, scale, indices[..(count + 1)], out var expanded, out count) ||
                expanded.Radius <= current.Radius)
                return false;

            current = expanded;
            i = -1;
        }

        var center = origin.Along(current.Center.OffsetFrom(default), scale);
        var radius = 0d;
        foreach (var point in points)
            radius = Math.Max(radius, point.OffsetFrom(center).Length);
        if (!center.IsFinite || !double.IsFinite(radius))
            return false;

        sphere = new(center, radius);
        indices[..count].CopyTo(supportIndices);
        supportCount = count;
        return true;
    }

    private bool ContainsLocally(Point3d point) =>
        point.OffsetFrom(Center).Length <= Radius + 32 * Roundoff * (1 + Radius);

    private static bool TryExpand(ReadOnlySpan<Point3d> points, Point3d origin, double scale, Span<int> indices,
        out Sphere3d sphere, out int count)
    {
        sphere = default;
        count = 0;
        Span<Point3d> local = stackalloc Point3d[5];
        for (var i = 0; i < indices.Length; i++)
            local[i] = Normalize(points[indices[i]], origin, scale);

        Span<Point3d> support = stackalloc Point3d[4];
        var bestMask = 0;
        var best = new Sphere3d(default, double.PositiveInfinity);
        for (var mask = 1; mask < 1 << indices.Length; mask++)
        {
            var size = BitOperations.PopCount((uint)mask);
            if (size > support.Length)
                continue;

            var target = 0;
            for (var i = 0; i < indices.Length; i++)
                if ((mask & (1 << i)) != 0)
                    support[target++] = local[i];

            if (!TrySupportSphere(support[..size], out var candidate) ||
                candidate.Radius > best.Radius ||
                (candidate.Radius == best.Radius && size >= count))
                continue;

            if (!ContainsAll(candidate, local[..indices.Length]))
                continue;

            best = candidate;
            bestMask = mask;
            count = size;
        }

        if (bestMask == 0)
            return false;

        var write = 0;
        for (var i = 0; i < indices.Length; i++)
            if ((bestMask & (1 << i)) != 0)
                indices[write++] = indices[i];
        sphere = best;
        return true;
    }

    private static bool ContainsAll(Sphere3d sphere, ReadOnlySpan<Point3d> points)
    {
        foreach (var point in points)
            if (!sphere.ContainsLocally(point))
                return false;
        return true;
    }

    private static bool TrySupportSphere(ReadOnlySpan<Point3d> points, out Sphere3d sphere)
    {
        sphere = default;
        var first = points[0];
        var center = first;
        switch (points.Length)
        {
            case 2:
                center = first.Midpoint(points[1]);
                break;
            case 3:
                if (!Circle3d.TryGetCircumcenter(first, points[1], points[2], out center, out _))
                    return false;
                break;
            case 4:
                if (!TryGetCircumcenter(first, points[1], points[2], points[3], out center))
                    return false;
                break;
        }

        var radius = first.OffsetFrom(center).Length;
        if (!double.IsFinite(radius))
            return false;

        sphere = new(center, radius);
        return true;
    }
}
