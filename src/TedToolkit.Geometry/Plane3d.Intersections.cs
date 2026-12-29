// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/geom/plane_height.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct Plane3d
{
    /// <summary>Finds the unique point where three planes given by unit normals and signed heights meet.</summary>
    /// <param name="first">The first plane's unit normal and height in model units.</param>
    /// <param name="second">The second plane's unit normal and height in model units.</param>
    /// <param name="third">The third plane's unit normal and height in model units.</param>
    /// <returns>The finite meeting point when the absolute triple product of the normals is at least 1e-9, or null when there is no such point.</returns>
    public static Point3d? IntersectThreePlanes((Vector3d Normal, double Height) first,
        (Vector3d Normal, double Height) second, (Vector3d Normal, double Height) third)
    {
        var (a, da) = first;
        var (b, db) = second;
        var (c, dc) = third;
        // The native tolerance uses determinant_3_vectors and its six-term arithmetic order.
        var determinant = a.X * b.Y * c.Z - a.X * b.Z * c.Y + a.Y * b.Z * c.X - a.Y * b.X * c.Z
            + a.Z * b.X * c.Y - a.Z * b.Y * c.X;
        if (Math.Abs(determinant) < 1e-9 ||
            Math.Abs(a.LengthSquared - 1) > Line3d.EffectiveZero ||
            Math.Abs(b.LengthSquared - 1) > Line3d.EffectiveZero ||
            Math.Abs(c.LengthSquared - 1) > Line3d.EffectiveZero)
            return null;

        // The solver receives each plane's normal scaled to its height as its point on that plane.
        var numerator = b.Cross(c).Scale(a.Scale(da).Dot(a))
            .Add(c.Cross(a).Scale(b.Scale(db).Dot(b)))
            .Add(a.Cross(b).Scale(c.Scale(dc).Dot(c)));
        var point = numerator.Divide(determinant).AsPoint();
        return point.IsFinite ? point : null;
    }

    /// <summary>Finds the finite intersections of an infinite line with a set of planes.</summary>
    /// <param name="from">The first point defining the line and the reference for measured distances.</param>
    /// <param name="to">The second point defining the line.</param>
    /// <param name="planes">The planes as unit normals and signed heights in model units.</param>
    /// <param name="close">The model-space distance at or below which the two points define no line.</param>
    /// <returns>The intersections and their unsigned distances from <paramref name="from"/>, in the supplied plane order. Parallel and nearly parallel planes are skipped.</returns>
    public static (double Distance, Point3d Point)[] IntersectLineWithPlanes(Point3d from, Point3d to,
        ReadOnlySpan<(Vector3d Normal, double Height)> planes, double close)
    {
        var direction = to.OffsetFrom(from);
        var length = Math.Sqrt(direction.LengthSquared);
        if (double.IsNaN(length) || length <= close)
            return [];

        var origin = from.OffsetFrom(default);
        var bound = 1e-9 * length;
        var result = new List<(double Distance, Point3d Point)>();
        foreach (var (normal, height) in planes)
        {
            var along = normal.Dot(direction);
            if (Math.Abs(along) <= bound)
                continue;
            var point = from.Along(direction, (height - normal.Dot(origin)) / along);
            if (point.IsFinite)
                result.Add((Math.Sqrt(point.OffsetFrom(from).LengthSquared), point));
        }
        return result.ToArray();
    }
}
