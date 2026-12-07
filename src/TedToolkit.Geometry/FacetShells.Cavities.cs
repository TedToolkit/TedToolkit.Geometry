// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cavity ownership in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetShells
{
    internal static bool TryAssignCavities(FacetShellData[] shells, out int?[] owners)
    {
        owners = [];
        var assigned = new int?[shells.Length];
        if (shells.Length < 2)
        {
            owners = assigned;
            return true;
        }
        var measures = shells.Select(s => FacetSourceMesh.Measure(s.Points, s.Triangles, 1_000)).ToArray();
        var candidates = Enumerable.Range(0, shells.Length).Where(i => measures[i].SignedVolume > 0)
            .OrderBy(i => measures[i].SignedVolume).ToArray();
        var triangles = new (Point3d A, Point3d B, Point3d C)[shells.Length][];
        for (var hole = 0; hole < shells.Length; hole++)
        {
            var inside = measures[hole];
            if (!(inside.SignedVolume < 0) || inside.Bounds is not { } innerBounds || shells[hole].Points.Length == 0)
                continue;
            var probe = shells[hole].Points[0];
            foreach (var candidate in candidates)
            {
                var outer = measures[candidate];
                if (outer.SignedVolume <= -inside.SignedVolume || outer.Bounds is not { } outerBounds || !Contains(outerBounds, innerBounds))
                    continue;
                if (triangles[candidate] is null)
                {
                    if (!TryGetSolidTriangles(shells[candidate], out var solid))
                        return false;
                    triangles[candidate] = solid;
                }
                if (Math.Abs(WindingNumber(triangles[candidate], probe)) > .5)
                {
                    assigned[hole] = candidate;
                    break;
                }
            }
        }
        owners = assigned;
        return true;
    }

    internal static bool TryOrientMaterialBoundary(FacetShellData input, out FacetShellData result)
    {
        result = default;
        if (!FacetSourceMesh.TryWeld(input.Points, input.Triangles, 1e-3, out var points, out var triangles))
            return false;
        var shells = GetIslands(new(points, triangles));
        if (!TryAssignCavities(shells, out var owners))
            return false;
        if (!owners.Any(owner => owner.HasValue))
        {
            if (!FacetSourceMesh.TryOrient(points, triangles, out var oriented))
                return false;
            result = new(points, oriented);
            return true;
        }

        var positions = new List<Point3d>();
        var faces = new List<(uint, uint, uint)>();
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var offset = (uint)positions.Count;
            var volume = FacetSourceMesh.Measure(shell.Points, shell.Triangles, 1_000).SignedVolume;
            var flip = !owners[i].HasValue && volume < 0;
            positions.AddRange(shell.Points);
            foreach (var (a, b, c) in shell.Triangles)
                faces.Add(flip ? (a + offset, c + offset, b + offset) : (a + offset, b + offset, c + offset));
        }
        result = new(positions.ToArray(), faces.ToArray());
        return true;
    }

    private static bool Contains((Point3d Min, Point3d Max) outer, (Point3d Min, Point3d Max) inner) =>
        outer.Min.X <= inner.Min.X && inner.Max.X <= outer.Max.X &&
        outer.Min.Y <= inner.Min.Y && inner.Max.Y <= outer.Max.Y &&
        outer.Min.Z <= inner.Min.Z && inner.Max.Z <= outer.Max.Z;

    private static bool TryGetSolidTriangles(FacetShellData shell, out (Point3d A, Point3d B, Point3d C)[] points)
    {
        points = new (Point3d, Point3d, Point3d)[shell.Triangles.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var (a, b, c) = shell.Triangles[i];
            if (a >= shell.Points.Length || b >= shell.Points.Length || c >= shell.Points.Length)
                return false;
            var (first, second, third) = (shell.Points[a], shell.Points[b], shell.Points[c]);
            if (!first.IsFinite || !second.IsFinite || !third.IsFinite)
                return false;
            points[i] = (first, second, third);
        }
        return true;
    }

    private static double WindingNumber((Point3d A, Point3d B, Point3d C)[] triangles, Point3d point)
    {
        var angle = 0d;
        foreach (var (first, second, third) in triangles)
        {
            var (a, b, c) = (first.OffsetFrom(point), second.OffsetFrom(point), third.OffsetFrom(point));
            var (la, lb, lc) = (Math.Sqrt(a.LengthSquared), Math.Sqrt(b.LengthSquared), Math.Sqrt(c.LengthSquared));
            angle += 2 * Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
        }
        return angle / (4 * Math.PI);
    }
}
