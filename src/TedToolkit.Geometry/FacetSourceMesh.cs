// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's source facet operations in faceted_exchange/mesh.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetSourceMesh
{
    internal static bool TryWeld(ReadOnlySpan<Point3d> points, ReadOnlySpan<(uint A, uint B, uint C)> triangles,
        double tolerance, out Point3d[] weldedPoints, out (uint A, uint B, uint C)[] weldedTriangles)
    {
        weldedPoints = [];
        weldedTriangles = [];
        var width = 2 * tolerance;
        if (!(tolerance > 0 && double.IsFinite(width)))
            return false;
        var toleranceSquared = tolerance * tolerance;
        var cells = new Dictionary<(long, long, long), List<uint>>();
        var kept = new List<Point3d>();
        var remap = new uint[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var point = points[i];
            if (!point.IsFinite)
                return false;
            var (x, dx) = Index(point.X / width);
            var (y, dy) = Index(point.Y / width);
            var (z, dz) = Index(point.Z / width);
            var found = Find(point, x, y, z, dx, dy, dz);
            if (found is { } retained)
            {
                remap[i] = retained;
                continue;
            }
            var key = (x, y, z);
            if (!cells.TryGetValue(key, out var list))
            {
                list = [];
                cells.Add(key, list);
            }
            var id = (uint)kept.Count;
            remap[i] = id;
            list.Add(id);
            kept.Add(point);
        }

        var faces = new List<(uint, uint, uint)>(triangles.Length);
        foreach (var (a, b, c) in triangles)
        {
            if (a >= remap.Length || b >= remap.Length || c >= remap.Length)
                return false;
            var (first, second, third) = (remap[a], remap[b], remap[c]);
            if (first != second && second != third && third != first)
                faces.Add((first, second, third));
        }
        weldedPoints = kept.ToArray();
        weldedTriangles = faces.ToArray();
        return true;

        uint? Find(Point3d point, long x, long y, long z, int dx, int dy, int dz)
        {
            // Keep the source search order when two retained points are both within tolerance.
            for (var i = 0; i <= 1; i++)
            for (var j = 0; j <= 1; j++)
            for (var k = 0; k <= 1; k++)
            {
                if (!TryShift(x, i * dx, out var ix) || !TryShift(y, j * dy, out var iy) || !TryShift(z, k * dz, out var iz) ||
                    !cells.TryGetValue((ix, iy, iz), out var neighbors))
                    continue;
                foreach (var candidate in neighbors)
                {
                    if (point.OffsetFrom(kept[(int)candidate]).LengthSquared <= toleranceSquared)
                        return candidate;
                }
            }
            return null;
        }

        static (long Cell, int Neighbor) Index(double at)
        {
            var floor = Math.Floor(at);
            return (long.CreateSaturating(floor), at - floor < .5 ? -1 : 1);
        }

        static bool TryShift(long value, int step, out long shifted)
        {
            shifted = value;
            if ((value == long.MinValue && step < 0) || (value == long.MaxValue && step > 0))
                return false;
            shifted += step;
            return true;
        }
    }

    internal static (double SignedVolume, double Area, Point3d Center, (Point3d Min, Point3d Max)? Bounds, bool Closed)
        Measure(ReadOnlySpan<Point3d> positions, ReadOnlySpan<(uint A, uint B, uint C)> triangles, double closureScale)
    {
        if (positions.IsEmpty)
            return default;

        var origin = positions[0];
        var ids = new Dictionary<(long, long, long), int>();
        var edges = new Dictionary<(int, int), long>();
        var missing = false;
        var sixVolume = 0d;
        var volume = 0d;
        var area = 0d;
        var moment = default(Vector3d);
        var minimum = origin;
        var maximum = origin;
        foreach (var point in positions)
        {
            minimum = new(point.X < minimum.X ? point.X : minimum.X, point.Y < minimum.Y ? point.Y : minimum.Y,
                point.Z < minimum.Z ? point.Z : minimum.Z);
            maximum = new(point.X > maximum.X ? point.X : maximum.X, point.Y > maximum.Y ? point.Y : maximum.Y,
                point.Z > maximum.Z ? point.Z : maximum.Z);
        }
        foreach (var (first, second, third) in triangles)
        {
            if (first >= positions.Length || second >= positions.Length || third >= positions.Length)
            {
                missing = true;
                continue;
            }
            var pa = positions[(int)first];
            var pb = positions[(int)second];
            var pc = positions[(int)third];
            var a = pa.OffsetFrom(origin);
            var b = pb.OffsetFrom(origin);
            var c = pc.OffsetFrom(origin);
            var part = a.Dot(b.Cross(c));
            sixVolume += part;
            volume += part / 6;
            moment = moment.Add(a.Add(b).Add(c).Scale(part / 6).Divide(4));
            var normal = pb.OffsetFrom(pa).Cross(pc.OffsetFrom(pa));
            area += Math.Sqrt(normal.LengthSquared) / 2;

            var (ia, ib, ic) = (GetId(pa), GetId(pb), GetId(pc));
            Count(ia, ib);
            Count(ib, ic);
            Count(ic, ia);
        }

        var center = origin.Along(moment.Divide(volume), 1);
        if (Math.Abs(volume) < 1e-9)
        {
            var mean = default(Vector3d);
            foreach (var point in positions)
                mean = mean.Add(point.OffsetFrom(default).Divide(positions.Length));
            center = mean.AsPoint();
        }
        return (sixVolume / 6, area, center, (minimum, maximum),
            !missing && edges.Count > 0 && edges.Values.All(net => net == 0));

        int GetId(Point3d point)
        {
            var key = (Quantize(point.X), Quantize(point.Y), Quantize(point.Z));
            if (ids.TryGetValue(key, out var id))
                return id;
            id = ids.Count;
            ids.Add(key, id);
            return id;
        }

        long Quantize(double coordinate) =>
            long.CreateSaturating(Math.Round(coordinate * closureScale, MidpointRounding.AwayFromZero));

        void Count(int from, int to)
        {
            if (from == to)
                return;
            var key = (Math.Min(from, to), Math.Max(from, to));
            edges[key] = edges.GetValueOrDefault(key) + (from < to ? 1 : -1);
        }
    }
}
