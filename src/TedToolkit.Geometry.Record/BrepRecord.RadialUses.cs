// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

public sealed partial record BrepRecord
{
    private void ValidateRadialUses()
    {
        var walked = WalkRadialUses();
        for (var index = 0; index < Edges.Length; index++)
        {
            if (Edges[index].Uses is not { } supplied)
                continue;
            var expected = walked[index];
            Require(!supplied.IsDefault && supplied.Length == (expected?.Count ?? 0),
                "The radial list must name every occurrence of the edge.");
            if (expected is null)
                continue;
            Require(supplied[0] == expected[0], "The radial list must start with the edge's primary occurrence.");
            var remaining = expected.ToHashSet();
            foreach (var use in supplied)
                Require(remaining.Remove(use), "The radial list contains a repeated or invalid occurrence.");
        }
    }

    internal BrepRecord ReanchorRadialUses()
    {
        if (!Edges.Any(edge => edge.Uses.HasValue))
            return this;
        var walked = WalkRadialUses();
        var edges = Edges.ToBuilder();
        for (var index = 0; index < edges.Count; index++)
        {
            if (edges[index].Uses is not { Length: > 1 } cycle)
                continue;
            var first = cycle.IndexOf(walked[index]![0]);
            if (first == 0)
                continue;
            edges[index] = edges[index] with { Uses = RotateRadialUses(cycle, first) };
        }
        return this with { Edges = edges.MoveToImmutable() };
    }

    private BrepRecord WithCanonicalRadialUses(BrepRecord source, IReadOnlyList<int> sourceFaces, IReadOnlyList<int> sourceEdges)
    {
        var faces = new int[source.Faces.Length];
        Array.Fill(faces, -1);
        for (var index = 0; index < sourceFaces.Count; index++)
            faces[sourceFaces[index]] = index;

        var walked = WalkRadialUses(includeImplicit: true);
        return this with
        {
            Edges = [.. Edges.Select((edge, index) => edge with
            {
                Uses = CanonicalRadialUses(source.Edges[sourceEdges[index]].Uses, faces, walked[index]),
            })],
        };
    }

    // SolidCore solidcore-record/src/brep/part.rs::part_uses keeps the authored cyclic order
    // when its surviving occurrences agree exactly with the walk.
    private static ImmutableArray<EdgeUseReferenceRecord> CanonicalRadialUses(ImmutableArray<EdgeUseReferenceRecord>? authored,
        int[] faces, List<EdgeUseReferenceRecord>? walked)
    {
        if (walked is null)
            return [];
        if (authored is not { IsDefaultOrEmpty: false } cycle)
            return [.. walked];

        var remaining = walked.ToHashSet();
        var kept = ImmutableArray.CreateBuilder<EdgeUseReferenceRecord>(walked.Count);
        foreach (var sourceUse in cycle)
        {
            if (sourceUse.Face < 0 || sourceUse.Face >= faces.Length || faces[sourceUse.Face] < 0)
                continue;
            var use = sourceUse with { Face = faces[sourceUse.Face] };
            if (!remaining.Remove(use))
                return [.. walked];
            kept.Add(use);
        }
        if (remaining.Count != 0)
            return [.. walked];

        var retained = kept.MoveToImmutable();
        var first = retained.IndexOf(walked[0]);
        return first == 0 ? retained : RotateRadialUses(retained, first);
    }

    private static ImmutableArray<EdgeUseReferenceRecord> RotateRadialUses(ImmutableArray<EdgeUseReferenceRecord> cycle, int first)
    {
        var uses = ImmutableArray.CreateBuilder<EdgeUseReferenceRecord>(cycle.Length);
        for (var i = 0; i < cycle.Length; i++)
            uses.Add(cycle[(first + i) % cycle.Length]);
        return uses.MoveToImmutable();
    }

    private List<EdgeUseReferenceRecord>?[] WalkRadialUses(bool includeImplicit = false)
    {
        var walked = new List<EdgeUseReferenceRecord>?[Edges.Length];
        var visited = new bool[Faces.Length];
        foreach (var region in Regions)
            foreach (var shell in region.Shells)
                foreach (var face in Shells[shell.Shell].Faces)
                    Visit(face.Face, face.IsReversed ^ shell.IsReversed);
        for (var index = 0; index < Faces.Length; index++)
            Visit(index, Faces[index].FirstSideIsReversed);

        return walked;

        void Visit(int faceId, bool reverse)
        {
            if (visited[faceId])
                return;
            visited[faceId] = true;
            var loops = Faces[faceId].Loops;
            for (var loop = 0; loop < loops.Length; loop++)
            {
                var trims = Loops[loops[loop]].Trims;
                for (var i = 0; i < trims.Length; i++)
                {
                    var position = reverse ? trims.Length - 1 - i : i;
                    var trim = trims[position];
                    if (trim.Edge is int edge && (includeImplicit || Edges[edge].Uses.HasValue))
                        (walked[edge] ??= []).Add(new(faceId, loop, position, trim.IsReversed));
                }
            }
        }
    }
}
