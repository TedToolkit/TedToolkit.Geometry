// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sheet-only path in solidcore-convert/src/brep/record.rs::{canonical,split_touching}.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    private static (BrepRecord Record, BrepRecordOrder Order)? WriteOrderedSweepRecord(BrepRecord source,
        ImmutableArray<BrepFaceId> faceWalk)
    {
        if (source.Regions is not [{ IsExterior: true } exterior] || exterior.Shells.Any(use => use.IsReversed))
            throw new InvalidOperationException("The ordered sweep requires exterior sheet shells.");
        var sheetWalk = exterior.Shells.Select(use => (use.Shell,
            source.Shells[use.Shell].Faces.Where(side => !side.IsReversed).ToImmutableArray())).ToArray();
        var trimWalk = new Dictionary<EdgeUseReferenceRecord, int>();
        foreach (var id in faceWalk)
        {
            var face = source.Faces[id.Index];
            for (var li = 0; li < face.Loops.Length; li++)
            {
                var loop = source.Loops[face.Loops[li]];
                for (var ti = 0; ti < loop.Trims.Length; ti++)
                {
                    var trim = loop.Trims[ti];
                    if (trim.Edge.HasValue)
                        trimWalk.Add(new(id.Index, li, ti, trim.IsReversed), trimWalk.Count);
                }
            }
        }
        return WriteCrowdedSweepSheets(source, sheetWalk, trimWalk);
    }

    private static (BrepRecord Record, BrepRecordOrder Order)? WriteCrowdedSweepSheets(BrepRecord source,
        IReadOnlyList<(int Shell, ImmutableArray<FaceUseRecord> SameSides)> sheetWalk,
        IReadOnlyDictionary<EdgeUseReferenceRecord, int> trimWalk)
    {
        if (!source.Edges.Any(edge => edge.Uses is { Length: > 2 }))
            return null;
        if (source.Regions is not [{ IsExterior: true } exterior] ||
            exterior.Shells.Length != source.Shells.Length || sheetWalk.Count != source.Shells.Length)
            throw new InvalidOperationException("The sweep trace must describe a single exterior containing sheets.");

        var shells = source.Shells.ToBuilder();
        var faces = source.Faces.ToBuilder();
        var membership = ImmutableArray.CreateBuilder<ShellUseRecord>(sheetWalk.Count);
        var visited = new HashSet<int>();
        // Native Side::Sheet keeps Same in the runtime shell's walk. Same can reverse the managed
        // face's natural chart, so neither compact side selection nor order can be inferred here.
        foreach (var (index, sameSides) in sheetWalk)
        {
            if (!visited.Add(index) || !exterior.Shells.Contains(new ShellUseRecord(index, false)))
                throw new InvalidOperationException("A sweep sheet is missing or appears twice in the exterior.");
            var shell = shells[index];
            var bothSides = shell.Faces.ToHashSet();
            if (sameSides.IsDefaultOrEmpty || !shell.WireEdges.IsEmpty || shell.Vertex.HasValue ||
                bothSides.Count != shell.Faces.Length || shell.Faces.Length != 2 * sameSides.Length)
                throw new InvalidOperationException("A sweep sheet must contain both sides of each face.");
            foreach (var side in sameSides)
            {
                if (!bothSides.Remove(side) || !bothSides.Remove(side with { IsReversed = !side.IsReversed }))
                    throw new InvalidOperationException("A sweep sheet trace omits or repeats a face side.");
                faces[side.Face] = faces[side.Face] with { FirstSideIsReversed = side.IsReversed };
            }
            shells[index] = shell with { Faces = sameSides };
            membership.Add(new(index, false));
        }

        var compact = source with
        {
            Faces = faces.MoveToImmutable(),
            Shells = shells.MoveToImmutable(),
            Regions = [exterior with { Shells = membership.MoveToImmutable() }],
        };
        var (split, edgeSources, vertexSources) = SeparateTouchingTopology(compact.ReanchorRadialUses(), trimWalk);
        var part = split.CreateCanonicalPart();
        return (part.Record, new(part.Record,
            [.. part.SourceFaces.Select(index => new BrepFaceId(index))],
            [.. part.SourceEdges.Select(index => edgeSources[index])],
            [.. part.SourceVertices.Select(index => vertexSources[index])]));
    }
}
