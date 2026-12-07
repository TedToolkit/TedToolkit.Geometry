// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/geometry.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal sealed class FacetProfileExtrusion(Point2d[] outer, Point2d[][] holes, double depth, Vector3d direction,
    Transform3d placement, ImmutableArray<bool> analyticRings)
{
    internal Point2d[] Outer => outer;
    internal Point2d[][] Holes => holes;
    internal double Depth => depth;
    internal Transform3d Placement => placement;
    internal ImmutableArray<bool> AnalyticRings => analyticRings;

    internal Vector3d SweepVector
    {
        get
        {
            var length = double.MaxNumber(Math.Sqrt(direction.LengthSquared), 1e-12);
            return direction.Divide(length).Scale(depth);
        }
    }

    internal double GetVolume()
    {
        var length = direction.Length;
        if (!double.IsFinite(length) || length <= 1e-12)
            return 0;
        var voids = 0d;
        foreach (var hole in holes)
            voids += Math.Abs(FacetPolygonTriangulation.SignedArea(hole));
        return (Math.Abs(FacetPolygonTriangulation.SignedArea(outer)) - voids) * depth * Math.Abs(direction.Z / length);
    }

    internal bool? GetStraightDirection()
    {
        var length = Math.Sqrt(direction.LengthSquared);
        return double.IsFinite(length) && length > 1e-12 && direction.X == 0 && direction.Y == 0 && outer.Length >= 3
            ? direction.Z < 0
            : null;
    }

    internal (Point3d Min, Point3d Max)? GetBounds()
    {
        var sweep = SweepVector;
        Point3d? minimum = null;
        Point3d maximum = default;
        IncludeRing(outer);
        foreach (var hole in holes)
        {
            if (hole.Length >= 3)
                IncludeRing(hole);
        }
        return minimum is { } min ? (min, maximum) : null;

        void IncludeRing(Point2d[] ring)
        {
            foreach (var corner in ring)
            {
                Include(Place(corner, default));
                Include(Place(corner, sweep));
            }
        }

        void Include(Point3d point)
        {
            if (minimum is not { } min)
            {
                minimum = maximum = point;
                return;
            }
            minimum = new Point3d(point.X < min.X ? point.X : min.X, point.Y < min.Y ? point.Y : min.Y,
                point.Z < min.Z ? point.Z : min.Z);
            maximum = new Point3d(point.X > maximum.X ? point.X : maximum.X, point.Y > maximum.Y ? point.Y : maximum.Y,
                point.Z > maximum.Z ? point.Z : maximum.Z);
        }
    }

    internal (Point3d[] Points, (uint A, uint B, uint C)[] Triangles) CreateMesh()
    {
        var (points, caps) = FacetPolygonTriangulation.Triangulate(outer, holes);
        var sweep = SweepVector;
        var positions = new Point3d[checked(points.Length * 2)];
        for (var i = 0; i < points.Length; i++)
        {
            positions[i] = Place(points[i], default);
            positions[i + points.Length] = Place(points[i], sweep);
        }
        var offset = (uint)points.Length;
        var up = sweep.Z >= 0;
        var triangles = new List<(uint A, uint B, uint C)>();
        foreach (var (a, b, c) in caps)
        {
            triangles.Add(up ? (a, c, b) : (a, b, c));
            triangles.Add(up ? (a + offset, b + offset, c + offset) : (a + offset, c + offset, b + offset));
        }
        var start = 0u;
        WriteWalls(outer, true);
        foreach (var hole in holes)
        {
            if (hole.Length >= 3)
                WriteWalls(hole, false);
        }
        return (positions, triangles.ToArray());

        void WriteWalls(Point2d[] ring, bool isOuter)
        {
            var outward = isOuter == (FacetPolygonTriangulation.SignedArea(ring) > 0);
            var count = (uint)ring.Length;
            for (uint i = 0; i < count; i++)
            {
                var a = start + i;
                var b = start + (i + 1) % count;
                var (first, second) = outward == up ? (a, b) : (b, a);
                triangles.Add((first, second, second + offset));
                triangles.Add((first, second + offset, first + offset));
            }
            start += count;
        }
    }

    private Point3d Place(Point2d p, Vector3d offset) =>
        placement.Transform(new Point3d(p.X + offset.X, p.Y + offset.Y, offset.Z));
}
