// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism recovery in faceted_exchange/decode_geometry.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal sealed record RecoveredFacetPrism(Point2d[] Section, double Depth, Point3d Origin, Vector3d XAxis, Vector3d ZAxis);

internal static class FacetPrismRecovery
{
    private const double CornerTolerance = 1e-3;

    internal static RecoveredFacetPrism? RecoverBox(ReadOnlySpan<Point3d> positions)
    {
        var corners = new List<Point3d>(8);
        foreach (var point in positions)
        {
            if (corners.Exists(other => Near(point, other)))
                continue;
            corners.Add(point);
            if (corners.Count > 8)
                return null;
        }
        if (corners.Count != 8)
            return null;
        var origin = corners[0];
        for (var i = 1; i < corners.Count; i++)
        for (var j = i + 1; j < corners.Count; j++)
        for (var k = j + 1; k < corners.Count; k++)
        {
            var (a, b, c) = (corners[i].OffsetFrom(origin), corners[j].OffsetFrom(origin), corners[k].OffsetFrom(origin));
            if (!Square(a, b) || !Square(b, c) || !Square(a, c))
                continue;
            var found = true;
            for (var mask = 0; mask < 8 && found; mask++)
            {
                var predicted = origin.Along(a, mask & 1).Along(b, (mask >> 1) & 1).Along(c, (mask >> 2) & 1);
                found = corners.Exists(corner => Near(corner, predicted));
            }
            if (!found)
                continue;
            if (!(a.Cross(b).Dot(c) > 0))
                (a, b) = (b, a);
            var (width, height, depth) = (Length(a), Length(b), Length(c));
            return new([new(0, 0), new(width, 0), new(width, height), new(0, height)],
                depth, origin, a.Divide(width), c.Divide(depth));
        }
        return null;
    }

    internal static RecoveredFacetPrism? RecoverFromFaces(Point3d[] positions,
        ReadOnlySpan<(uint A, uint B, uint C)> triangles, double volume)
    {
        if (triangles.IsEmpty || triangles.Length > 4096 || !double.IsFinite(volume) || volume < 1e-6)
            return null;
        var normals = new Vector3d[triangles.Length];
        for (var i = 0; i < triangles.Length; i++)
        {
            var (a, b, c) = triangles[i];
            if (a >= positions.Length || b >= positions.Length || c >= positions.Length)
                return null;
            var origin = positions[a];
            var normal = positions[b].OffsetFrom(origin).Cross(positions[c].OffsetFrom(origin));
            var length = Length(normal);
            if (!(length >= 1e-9 && double.IsFinite(length)))
                return null;
            normals[i] = normal.Divide(length);
        }
        var tried = new List<Vector3d>();
        foreach (var axis in normals)
        {
            if (tried.Exists(known => Math.Abs(known.Dot(axis)) > 1 - 1e-9))
                continue;
            if (tried.Count == 32)
                break;
            tried.Add(axis);
            if (!TryCaps(triangles, normals, axis, out var near, out var far))
                continue;
            var low = Level(near[0].A, axis);
            var high = Level(far[0].A, axis);
            var depth = high - low;
            if (depth < 1e-6 || !Flat(near, low, axis) || !Flat(far, high, axis) || Boundary(near) is not { } ring)
                continue;
            var origin = positions[ring[0]];
            var seed = LeastAlignedAxis(axis);
            var projected = seed.Subtract(axis.Scale(seed.Dot(axis)));
            var length = Length(projected);
            if (!(length > 1e-12 && double.IsFinite(length)))
                return null;
            var x = projected.Divide(length);
            var y = axis.Cross(x);
            var profile = new Point2d[ring.Count];
            for (var i = 0; i < ring.Count; i++)
            {
                var local = positions[ring[i]].OffsetFrom(origin);
                profile[i] = new(local.Dot(x), local.Dot(y));
            }
            var area = Math.Abs(FacetPolygonTriangulation.SignedArea(profile));
            if (Math.Abs(area * depth - volume) <= 1e-6 * volume + 1e-3)
                return new(profile, depth, origin, x, axis);
        }
        return null;

        double Level(uint index, Vector3d axis) => axis.Dot(positions[index].OffsetFrom(default));

        bool Flat(List<(uint A, uint B, uint C)> cap, double at, Vector3d axis)
        {
            foreach (var (a, b, c) in cap)
            {
                if (!(Math.Abs(Level(a, axis) - at) < CornerTolerance && Math.Abs(Level(b, axis) - at) < CornerTolerance &&
                    Math.Abs(Level(c, axis) - at) < CornerTolerance))
                    return false;
            }
            return true;
        }
    }

    private static bool TryCaps(ReadOnlySpan<(uint A, uint B, uint C)> triangles, Vector3d[] normals, Vector3d axis,
        out List<(uint A, uint B, uint C)> near, out List<(uint A, uint B, uint C)> far)
    {
        near = [];
        far = [];
        for (var i = 0; i < triangles.Length; i++)
        {
            var along = normals[i].Dot(axis);
            if (along > 1 - 1e-6)
                far.Add(triangles[i]);
            else if (along < -1 + 1e-6)
                near.Add(triangles[i]);
            else if (Math.Abs(along) > 1e-6)
                return false;
        }
        return near.Count > 0 && far.Count > 0;
    }

    private static List<uint>? Boundary(List<(uint A, uint B, uint C)> triangles)
    {
        var edges = new SortedSet<(uint From, uint To)>();
        foreach (var (a, b, c) in triangles)
        {
            Add(a, b);
            Add(b, c);
            Add(c, a);
        }
        if (edges.Count < 3)
            return null;
        var onward = new Dictionary<uint, uint>();
        foreach (var (from, to) in edges)
        {
            if (!onward.TryAdd(from, to))
                return null;
        }
        var (start, at) = edges.Min;
        var ring = new List<uint> { start };
        while (at != start && ring.Count < edges.Count)
        {
            ring.Add(at);
            if (!onward.TryGetValue(at, out at))
                return null;
        }
        return at == start && ring.Count == edges.Count ? ring : null;

        void Add(uint a, uint b)
        {
            if (!edges.Remove((b, a)))
                edges.Add((a, b));
        }
    }

    private static Vector3d LeastAlignedAxis(Vector3d direction)
    {
        var (x, y, z) = (Math.Abs(direction.X), Math.Abs(direction.Y), Math.Abs(direction.Z));
        return x <= y && x <= z ? new(1, 0, 0) : y <= z ? new(0, 1, 0) : new(0, 0, 1);
    }

    private static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).MaximumMagnitude < CornerTolerance;

    private static bool Square(Vector3d a, Vector3d b) => Math.Abs(a.Dot(b)) < 1e-6 * Length(a) * Length(b);

    private static double Length(Vector3d vector) => Math.Sqrt(vector.LengthSquared);
}
