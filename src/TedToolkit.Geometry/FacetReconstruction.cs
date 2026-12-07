// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's mesh_reconstruction/faceted.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal sealed record ReconstructedFacet(Point3d Origin, Vector3d AxisU, Vector3d AxisV, uint[][] Loops);

internal sealed record ReconstructedFacets(Point3d[] Points, ReconstructedFacet[] Faces, int[][] Shells, int[][] Regions,
    double SourceVolume, double VolumeAllowance);

internal static partial class FacetReconstruction
{
    private const double Coplanar = 1e-7;

    internal static ReconstructedFacets? Build(FacetShellData mesh, CancellationToken cancellationToken)
    {
        var owners = IndexDirectedSides(mesh.Triangles);
        var groups = new int[mesh.Triangles.Length];
        Array.Fill(groups, -1);
        var normals = GroupCoplanarTriangles(mesh, owners, groups, cancellationToken);
        var rims = new List<(uint Start, uint End)>[normals.Count];
        for (var i = 0; i < rims.Length; i++)
            rims[i] = [];
        foreach (var (edge, triangle) in owners)
        {
            var group = groups[triangle];
            if (groups[owners[(edge.End, edge.Start)]] != group)
                rims[group].Add(edge);
        }
        var faces = new ReconstructedFacet[rims.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var normal = normals[i];
            var loops = WalkLoops(mesh, owners, rims[i], normal);
            if (loops is null)
                return null;
            var candidate = Math.Abs(normal.Z) > .9 ? new Vector3d(1, 0, 0) : new(-normal.Y, normal.X, 0);
            var horizontal = candidate.Subtract(normal.Scale(candidate.Dot(normal)));
            if (!horizontal.TryNormalizeDirection(out var u) || !normal.Cross(u).TryNormalizeDirection(out var v))
                return null;
            faces[i] = new(mesh.Points[loops[0][0]], u, v, loops);
        }
        var shells = FindShells(mesh, owners, groups, cancellationToken);
        if (shells is null)
            return null;
        var regions = AssignRegions(mesh, shells, cancellationToken);
        if (regions is null)
            return null;
        var bounds = Bounds3d.Empty;
        foreach (var point in mesh.Points)
            bounds = bounds.Include(point);
        var volume = FacetSourceMesh.Measure(mesh.Points, mesh.Triangles, 1_000).SignedVolume;
        if (!(volume > 0 && double.IsFinite(volume)))
            return null;
        return new(mesh.Points, faces, [.. shells.Select(shell => shell.Faces)], regions,
            volume, volume * 1e-6 + Coplanar * bounds.Max.OffsetFrom(bounds.Min).LengthSquared);
    }

    private static List<Vector3d> GroupCoplanarTriangles(FacetShellData mesh, Dictionary<(uint Start, uint End), int> owners,
        int[] groups, CancellationToken cancellationToken)
    {
        var normals = new List<Vector3d>();
        var pending = new Stack<int>();
        Span<int> neighbors = stackalloc int[3];
        for (var seed = 0; seed < groups.Length; seed++)
        {
            if (groups[seed] >= 0)
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var (a, b, c) = mesh.Triangles[seed];
            var origin = mesh.Points[a];
            var area = mesh.Points[b].OffsetFrom(origin).Cross(mesh.Points[c].OffsetFrom(origin));
            var normal = area.Divide(Math.Sqrt(area.LengthSquared));
            var group = normals.Count;
            normals.Add(normal);
            groups[seed] = group;
            pending.Push(seed);
            while (pending.TryPop(out var i))
            {
                GetNeighbors(mesh.Triangles[i], owners, neighbors);
                foreach (var j in neighbors)
                {
                    if (groups[j] >= 0)
                        continue;
                    var (p, q, r) = mesh.Triangles[j];
                    var (first, second, third) = (mesh.Points[p], mesh.Points[q], mesh.Points[r]);
                    if (Math.Abs(normal.Dot(first.OffsetFrom(origin))) > Coplanar ||
                        Math.Abs(normal.Dot(second.OffsetFrom(origin))) > Coplanar ||
                        Math.Abs(normal.Dot(third.OffsetFrom(origin))) > Coplanar ||
                        second.OffsetFrom(first).Cross(third.OffsetFrom(first)).Dot(normal) <= 0)
                        continue;
                    groups[j] = group;
                    pending.Push(j);
                }
            }
        }
        return normals;
    }

    private static uint[][]? WalkLoops(FacetShellData mesh, Dictionary<(uint Start, uint End), int> owners,
        List<(uint Start, uint End)> edges, Vector3d normal)
    {
        edges.Sort(static (a, b) => Undirected(a.Start, a.End).CompareTo(Undirected(b.Start, b.End)));
        var boundary = edges.ToHashSet();
        var unused = new HashSet<(uint Start, uint End)>(edges);
        var loops = new List<uint[]>();
        var outer = -1;
        foreach (var first in edges)
        {
            if (!unused.Contains(first))
                continue;
            var chain = new List<uint>();
            var edge = first;
            do
            {
                if (!unused.Remove(edge))
                    return null;
                chain.Add(edge.Start);
                if (!TryNextSide(mesh, owners, boundary, edge, out edge))
                    return null;
            } while (edge != first);
            if (chain.Count < 3)
                return null;
            var origin = mesh.Points[chain[0]];
            var area = default(Vector3d);
            for (var i = 1; i + 1 < chain.Count; i++)
                area = area.Add(mesh.Points[chain[i]].OffsetFrom(origin).Cross(mesh.Points[chain[i + 1]].OffsetFrom(origin)));
            if (outer < 0 && area.Dot(normal) > 0)
                outer = loops.Count;
            loops.Add([.. chain]);
        }
        if (outer < 0)
            return null;
        (loops[0], loops[outer]) = (loops[outer], loops[0]);
        return [.. loops];
    }

    private static bool TryNextSide(FacetShellData mesh, Dictionary<(uint Start, uint End), int> owners,
        HashSet<(uint Start, uint End)> boundary, (uint Start, uint End) side, out (uint Start, uint End) next)
    {
        var current = side.End;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var (a, b, c) = mesh.Triangles[owners[side]];
            var third = a != side.Start && a != current ? a : b != side.Start && b != current ? b : c;
            next = (current, third);
            if (boundary.Contains(next))
                return true;
            side = (third, current);
        }
        next = default;
        return false;
    }

    private static (uint, uint) Undirected(uint a, uint b) => a < b ? (a, b) : (b, a);

    private static Dictionary<(uint Start, uint End), int> IndexDirectedSides((uint A, uint B, uint C)[] triangles)
    {
        var owners = new Dictionary<(uint Start, uint End), int>();
        for (var i = 0; i < triangles.Length; i++)
        {
            var (a, b, c) = triangles[i];
            owners.Add((a, b), i);
            owners.Add((b, c), i);
            owners.Add((c, a), i);
        }
        return owners;
    }

    private static void GetNeighbors((uint A, uint B, uint C) triangle, Dictionary<(uint Start, uint End), int> owners,
        Span<int> destination)
    {
        var (a, b, c) = triangle;
        destination[0] = owners[(b, a)];
        destination[1] = owners[(c, b)];
        destination[2] = owners[(a, c)];
    }
}
