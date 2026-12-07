// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sampled tube construction in SolidCore's faceted_exchange/mesh.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetSourceMesh
{
    internal static bool TryCreateTube(ReadOnlySpan<Point3d> path, double outerRadius, double? innerRadius, int sides,
        out Point3d[] positions, out (uint A, uint B, uint C)[] triangles)
    {
        positions = [];
        triangles = [];
        if (sides < 3 || !(outerRadius > 0 && double.IsFinite(outerRadius)) ||
            (innerRadius is { } bore && !(bore > 0 && bore < outerRadius)))
            return false;
        var points = new List<Point3d>();
        foreach (var point in path)
        {
            if (!point.IsFinite)
                return false;
            if (points.Count == 0 || Unit(point.OffsetFrom(points[^1])).HasValue)
                points.Add(point);
        }
        if (points.Count < 2)
            return false;

        var ringVertexCount = (long)sides * points.Count;
        var hollow = innerRadius.HasValue;
        var rings = hollow ? 2 : 1;
        if (ringVertexCount > Array.MaxLength / (2 * rings))
            return false;
        var ringLength = (int)ringVertexCount;
        var output = new Point3d[hollow ? ringLength * 2 : ringLength + 2];
        FillTubeRings(points, output.AsSpan(0, ringLength), outerRadius, sides);
        if (innerRadius is { } inner)
            FillTubeRings(points, output.AsSpan(ringLength), inner, sides);
        else
        {
            output[^2] = points[0];
            output[^1] = points[^1];
        }
        if (Array.Exists(output, p => !p.IsFinite))
            return false;

        var faces = new (uint A, uint B, uint C)[ringLength * 2 * rings];
        var cursor = 0;
        AddWalls(0, false);
        var last = (uint)(ringLength - sides);
        var coreOffset = (uint)ringLength;
        if (hollow)
            AddWalls(coreOffset, true);
        for (uint k = 0; k < sides; k++)
        {
            var next = (k + 1) % (uint)sides;
            if (hollow)
            {
                faces[cursor++] = (k, coreOffset + next, next);
                faces[cursor++] = (k, coreOffset + k, coreOffset + next);
                faces[cursor++] = (last + k, last + next, coreOffset + last + next);
                faces[cursor++] = (last + k, coreOffset + last + next, coreOffset + last + k);
            }
            else
            {
                faces[cursor++] = (coreOffset, next, k);
                faces[cursor++] = (coreOffset + 1, last + k, last + next);
            }
        }
        positions = output;
        triangles = faces;
        return true;

        void AddWalls(uint offset, bool reverse)
        {
            for (var i = 0; i < points.Count - 1; i++)
            for (uint k = 0; k < sides; k++)
            {
                var next = (k + 1) % (uint)sides;
                var lower = offset + (uint)(i * sides);
                var upper = lower + (uint)sides;
                var (a, b, c, d) = (lower + k, lower + next, upper + next, upper + k);
                faces[cursor++] = reverse ? (a, c, b) : (a, b, c);
                faces[cursor++] = reverse ? (a, d, c) : (a, c, d);
            }
        }
    }

    private static void FillTubeRings(List<Point3d> path, Span<Point3d> output, double radius, int sides)
    {
        var first = Direction(path, 0);
        var seed = Math.Abs(first.Z) < .9 ? new Vector3d(0, 0, 1) : new Vector3d(1, 0, 0);
        var normal = Unit(seed.Subtract(first.Scale(seed.Dot(first)))) ?? new Vector3d(1, 0, 0);
        var side = first.Cross(normal);
        var offsets = new Vector3d[sides];
        for (var k = 0; k < offsets.Length; k++)
        {
            var (sin, cos) = Math.SinCos(Math.Tau * k / sides);
            offsets[k] = normal.Scale(radius * cos).Add(side.Scale(radius * sin));
        }
        for (var i = 0; i < path.Count; i++)
        {
            var start = i * sides;
            if (i == 0 || i == path.Count - 1)
            {
                for (var k = 0; k < offsets.Length; k++)
                    output[start + k] = path[i].Along(offsets[k], 1);
                continue;
            }

            var before = Direction(path, i - 1);
            var after = Direction(path, i);
            var bisector = Unit(before.Add(after)) ?? before;
            var alignment = before.Dot(bisector);
            for (var k = 0; k < offsets.Length; k++)
            {
                // The upstream transport limits how far the ring can slide at sharp turns.
                var slide = alignment > .3 ? offsets[k].Dot(bisector) / alignment : 0;
                var corner = offsets[k].Subtract(before.Scale(slide));
                output[start + k] = path[i].Along(corner, 1);
                offsets[k] = corner.Subtract(after.Scale(corner.Dot(after)));
            }
        }
    }

    private static Vector3d Direction(List<Point3d> path, int index) =>
        Unit(path[index + 1].OffsetFrom(path[index])) ?? new Vector3d(0, 0, 1);

    private static Vector3d? Unit(Vector3d direction)
    {
        var length = Math.Sqrt(direction.LengthSquared);
        return length > 1e-9 && double.IsFinite(length) ? direction.Divide(length) : null;
    }
}
