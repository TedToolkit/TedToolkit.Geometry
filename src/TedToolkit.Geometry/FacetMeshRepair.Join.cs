// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts source body joining in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetMeshRepair
{
    internal static FacetShellData Join(IEnumerable<FacetShellData> input)
    {
        var tidied = input.SelectMany(PrepareShells).Where(part => part.Triangles.Length > 0).Select(Tidy).ToArray();
        var assembled = new Joined();
        for (var i = 0; i < tidied.Length; i++)
            assembled.Add(tidied[i].Mesh, (uint)i);
        var parents = Enumerable.Range(0, tidied.Length).ToArray();
        if (tidied.Length > 1)
        {
            RemoveRepeatedParts(assembled, tidied.Length);
            var (keep, connected) = WithoutDoubles(assembled.Points, assembled.Triangles, assembled.Parts, ChooseRule);
            foreach (var (a, b) in connected)
                Unite(parents, (int)assembled.Parts[a], (int)assembled.Parts[b]);
            if (keep.Count < assembled.Triangles.Count)
            {
                assembled.Triangles = keep.Select(i => assembled.Triangles[i]).ToList();
                assembled.Parts = keep.Select(i => assembled.Parts[i]).ToList();
            }
            RepairEdges(assembled.Points.ToArray(), assembled.Triangles, assembled.Parts);
        }

        var solidOwners = Enumerable.Range(0, tidied.Length)
            .Select(i => tidied[i].Closed ? (uint)Root(parents, i) : uint.MaxValue).ToArray();
        var first = SeparateEdgeFans(assembled.Triangles, assembled.Parts);
        if (FacetShells.IsExactlyClosed(first))
            return Outwards(first);
        var turned = assembled.Triangles.ToList();
        if (TurnOutward(assembled.Points, turned) && TryClose(turned, assembled.Parts) is { } oriented)
            return oriented;
        if (Flatten(assembled.Points, assembled.Triangles, assembled.Parts))
        {
            RepairEdges(assembled.Points.ToArray(), assembled.Triangles, assembled.Parts);
            if (TryClose(assembled.Triangles, assembled.Parts) is { } closed)
                return closed;
            if (TurnOutward(assembled.Points, assembled.Triangles) && TryClose(assembled.Triangles, assembled.Parts) is { } repaired)
                return repaired;
        }
        return first;

        DuplicateFaceRule ChooseRule(IReadOnlyList<int> group)
        {
            var originalOwner = assembled.Parts[group[0]];
            var apart = false;
            var solidCount = 0;
            foreach (var face in group)
            {
                var owner = assembled.Parts[face];
                apart |= owner != originalOwner;
                if (tidied[(int)owner].Closed)
                    solidCount++;
            }
            return apart && solidCount == 0 ? DuplicateFaceRule.KeepOne :
                apart && solidCount == group.Count ? DuplicateFaceRule.Meet : DuplicateFaceRule.Leave;
        }

        FacetShellData SeparateEdgeFans(IList<(uint A, uint B, uint C)> triangles, IList<uint> parts) =>
            Apart(assembled.Points, triangles, index => solidOwners[parts[index]]);

        FacetShellData? TryClose(IList<(uint A, uint B, uint C)> triangles, IList<uint> parts)
        {
            var shell = SeparateEdgeFans(triangles, parts);
            return FacetShells.IsExactlyClosed(shell) ? Outwards(shell) : null;
        }
    }

    private static (FacetShellData Mesh, bool Closed) Tidy(FacetShellData mesh)
    {
        var joined = new Joined();
        joined.Add(mesh, 0);
        if (TopologicallyClosed(joined.Triangles))
            return (joined.Compact(), true);
        var cancelled = Take(DuplicateFaceRule.Cancel);
        bool closed;
        if (cancelled.Count == 0)
        {
            joined.Triangles = Mended(Take(DuplicateFaceRule.KeepOne));
            closed = false;
        }
        else if (Shut(joined.Triangles))
            return (joined.Compact(), true);
        else
        {
            var repaired = Mended(cancelled);
            if (Shut(repaired))
            {
                joined.Triangles = repaired;
                closed = true;
            }
            else
            {
                joined.Triangles = Mended(Take(DuplicateFaceRule.KeepOne));
                closed = Shut(joined.Triangles);
            }
        }
        return (joined.Compact(), closed);

        List<(uint A, uint B, uint C)> Take(DuplicateFaceRule rule) =>
            WithoutDoubles(joined.Points, joined.Triangles, joined.Parts, _ => rule).Kept.Select(i => joined.Triangles[i]).ToList();

        List<(uint A, uint B, uint C)> Mended(List<(uint A, uint B, uint C)> triangles)
        {
            RepairEdges(joined.Points.ToArray(), triangles, Enumerable.Repeat(0u, triangles.Count).ToList());
            return triangles;
        }

        bool Shut(List<(uint A, uint B, uint C)> triangles) =>
            TopologicallyClosed(Apart(joined.Points, triangles, _ => 0).Triangles.ToList());
    }

    private static IEnumerable<FacetShellData> PrepareShells(FacetShellData source)
    {
        var valid = source.Triangles.Where(t => t.A < source.Points.Length && t.B < source.Points.Length && t.C < source.Points.Length).ToArray();
        var parent = Enumerable.Range(0, source.Points.Length).ToArray();
        foreach (var (a, b, c) in valid)
        {
            Unite(parent, (int)a, (int)b);
            Unite(parent, (int)b, (int)c);
        }
        var groups = valid.GroupBy(triangle => Root(parent, (int)triangle.A)).OrderBy(group => group.Key).ToArray();
        if (groups.Length < 2)
        {
            yield return source;
            yield break;
        }
        var open = new List<(uint A, uint B, uint C)>();
        foreach (var group in groups)
        {
            var triangles = group.ToList();
            if (TopologicallyClosed(triangles))
                yield return Cut(triangles);
            else
                open.AddRange(triangles);
        }
        if (open.Count > 0)
            yield return Cut(open);

        FacetShellData Cut(List<(uint A, uint B, uint C)> triangles)
        {
            var positions = new List<Point3d>();
            var remap = new Dictionary<uint, uint>();
            var compact = new (uint A, uint B, uint C)[triangles.Count];
            for (var i = 0; i < compact.Length; i++)
            {
                var (a, b, c) = triangles[i];
                compact[i] = (Use(a), Use(b), Use(c));
            }
            return new(positions.ToArray(), compact);

            uint Use(uint old)
            {
                if (remap.TryGetValue(old, out var id))
                    return id;
                id = (uint)positions.Count;
                positions.Add(source.Points[old]);
                remap.Add(old, id);
                return id;
            }
        }
    }

    private static void RemoveRepeatedParts(Joined source, int partsCount)
    {
        var parts = Enumerable.Range(0, partsCount).Select(_ => new List<(uint A, uint B, uint C)>()).ToArray();
        for (var i = 0; i < source.Triangles.Count; i++)
        {
            var (a, b, c) = source.Triangles[i];
            parts[source.Parts[i]].Add(a <= b && a <= c ? (a, b, c) : b <= c ? (b, c, a) : (c, a, b));
        }
        var seen = new HashSet<(uint, uint, uint)[]>(SequenceComparer<(uint, uint, uint)>.Instance);
        var repeated = new bool[parts.Length];
        for (var i = 0; i < parts.Length; i++)
        {
            parts[i].Sort();
            repeated[i] = !seen.Add(parts[i].ToArray());
        }
        var faces = new List<(uint, uint, uint)>();
        var owners = new List<uint>();
        for (var i = 0; i < source.Triangles.Count; i++)
        {
            var owner = source.Parts[i];
            if (repeated[owner])
                continue;
            faces.Add(source.Triangles[i]);
            owners.Add(owner);
        }
        source.Triangles = faces;
        source.Parts = owners;
    }

    private static bool TopologicallyClosed(List<(uint A, uint B, uint C)> triangles) =>
        triangles.Count > 0 && CountUses(triangles).Values.All(count => count == 2);

    private static FacetShellData Outwards(FacetShellData mesh) => FacetSourceMesh.Measure(mesh.Points, mesh.Triangles, 1_000).SignedVolume < 0
        ? mesh with { Triangles = [.. mesh.Triangles.Select(t => (t.A, t.C, t.B))] }
        : mesh;
}
