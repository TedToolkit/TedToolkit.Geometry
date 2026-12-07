// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's mesh_reconstruction/faceted.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    private sealed record Shell(int[] Faces, int[] Triangles, double Volume);

    private static Shell[]? FindShells(FacetShellData mesh, Dictionary<(uint Start, uint End), int> owners, int[] groups,
        CancellationToken cancellationToken)
    {
        var shells = new List<Shell>();
        var seen = new bool[groups.Length];
        var pending = new Stack<int>();
        Span<int> neighbors = stackalloc int[3];
        for (var seed = 0; seed < groups.Length; seed++)
        {
            if (seen[seed])
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var origin = mesh.Points[mesh.Triangles[seed].A];
            var faces = new SortedSet<int>();
            var triangles = new List<int>();
            var volume = 0d;
            pending.Push(seed);
            while (pending.TryPop(out var triangle))
            {
                if (seen[triangle])
                    continue;
                seen[triangle] = true;
                var indices = mesh.Triangles[triangle];
                var (a, b, c) = (mesh.Points[indices.A], mesh.Points[indices.B], mesh.Points[indices.C]);
                volume += a.OffsetFrom(origin).Dot(b.OffsetFrom(origin).Cross(c.OffsetFrom(origin))) / 6;
                triangles.Add(triangle);
                faces.Add(groups[triangle]);
                GetNeighbors(indices, owners, neighbors);
                foreach (var neighbor in neighbors)
                    if (!seen[neighbor])
                        pending.Push(neighbor);
            }
            if (volume == 0 || !double.IsFinite(volume))
                return null;
            shells.Add(new([.. faces], [.. triangles], volume));
        }
        return [.. shells];
    }

    private static int[][]? AssignRegions(FacetShellData mesh, Shell[] shells, CancellationToken cancellationToken)
    {
        var outer = Enumerable.Range(0, shells.Length).Where(i => shells[i].Volume > 0).ToArray();
        var cavities = new List<int>[shells.Length];
        foreach (var i in outer)
            cavities[i] = [];
        for (var i = 0; i < shells.Length; i++)
        {
            if (shells[i].Volume > 0)
                continue;
            var probe = mesh.Points[mesh.Triangles[shells[i].Triangles[0]].A];
            var owner = -1;
            foreach (var candidate in outer)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if ((owner < 0 || shells[candidate].Volume < shells[owner].Volume) &&
                    (outer.Length == 1 || Math.Abs(WindingNumber(mesh, shells[candidate].Triangles, probe)) > .5))
                    owner = candidate;
            }
            if (owner < 0)
                return null;
            cavities[owner].Add(i);
        }
        var regions = new List<int[]> { outer };
        foreach (var i in outer)
            regions.Add([i, .. cavities[i]]);
        return [.. regions];
    }

    private static double WindingNumber(FacetShellData mesh, int[] triangles, Point3d query)
    {
        var angle = 0d;
        foreach (var i in triangles)
        {
            var (first, second, third) = mesh.Triangles[i];
            var (a, b, c) = (mesh.Points[first].OffsetFrom(query), mesh.Points[second].OffsetFrom(query),
                mesh.Points[third].OffsetFrom(query));
            var (la, lb, lc) = (Math.Sqrt(a.LengthSquared), Math.Sqrt(b.LengthSquared), Math.Sqrt(c.LengthSquared));
            angle += 2 * Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
        }
        return angle / (4 * Math.PI);
    }
}
