// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the empty-side/material-owner grouping in solidcore-convert/src/brep/record.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    internal static BrepRecord ToBooleanResultRecord(Brep body, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var original = ToRecordCore(body, includeRadialUses: true);
        if (TryPairCombinedExteriorShells(body, original, cancellationToken) is not { } paired)
            return original;

        var (record, _, _) = SeparateTouchingTopology(paired.ReanchorRadialUses());
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static BrepRecord? TryPairCombinedExteriorShells(Brep body, BrepRecord source, CancellationToken cancellationToken)
    {
        if (source.Regions.Length < 3 || source.Faces.IsEmpty)
            return null;

        var exterior = -1;
        var listings = new int[source.Shells.Length];
        for (var region = 0; region < source.Regions.Length; region++)
        {
            if (source.Regions[region].IsExterior)
                exterior = region;
            foreach (var use in source.Regions[region].Shells)
                listings[use.Shell]++;
        }
        if (exterior < 0 || !source.Regions[exterior].Shells.Any(use => IsSingleFaceShell(use.Shell)))
            return null;

        // A changed exterior walk can rotate the primary without changing the kernel radial cycle.
        source.ReanchorRadialUses().ValidateStructure();
        var materialOuters = new Dictionary<int, ShellUseRecord>();
        for (var index = 0; index < source.Regions.Length; index++)
        {
            var region = source.Regions[index];
            if (!region.IsExterior && !region.IsVoid && !region.Shells.IsEmpty && IsSingleFaceShell(region.Shells[0].Shell))
                materialOuters.Add(region.Shells[0].Shell, region.Shells[0]);
        }
        if (materialOuters.Count < 2)
            return null;

        // Record the effective face sides, including the two listings of an already paired shell.
        var owners = new int[checked(2 * source.Faces.Length)];
        Array.Fill(owners, -1);
        foreach (var region in source.Regions)
            foreach (var use in region.Shells)
                foreach (var side in source.Shells[use.Shell].Faces)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var index = SideIndex(side, use.IsReversed);
                    if (owners[index] >= 0)
                        return null;
                    owners[index] = use.Shell;
                }
        if (owners.Contains(-1))
            return null;

        var replacements = new Dictionary<int, List<ShellUseRecord>>();
        var materialFaces = new Dictionary<int, List<FaceUseRecord>>();
        foreach (var outside in source.Regions[exterior].Shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!IsSingleFaceShell(outside.Shell))
                continue;
            var parts = new Dictionary<int, List<FaceUseRecord>>();
            var partOrder = new List<int>();
            foreach (var side in source.Shells[outside.Shell].Faces)
            {
                var mate = owners[SideIndex(side, !outside.IsReversed)];
                if (!materialOuters.TryGetValue(mate, out var material))
                {
                    parts.Clear();
                    break;
                }
                if (!parts.TryGetValue(mate, out var faces))
                {
                    partOrder.Add(mate);
                    parts.Add(mate, faces = []);
                }
                // Keep the exterior face walk within each group and store its exact opposite on the material side.
                faces.Add(side with { IsReversed = side.IsReversed ^ outside.IsReversed ^ !material.IsReversed });
            }
            if (parts.Count < 2 || parts.Any(part => part.Value.Count != source.Shells[part.Key].Faces.Length))
                continue;

            var outsideUses = new List<ShellUseRecord>(partOrder.Count);
            foreach (var mate in partOrder)
            {
                if (!materialFaces.TryAdd(mate, parts[mate]))
                    return null;
                var material = materialOuters[mate];
                outsideUses.Add(material with { IsReversed = !material.IsReversed });
            }
            replacements.Add(outside.Shell, outsideUses);
        }
        if (replacements.Count == 0 || !body.IsClosedTouchingSolids || body.CheckTopology(cancellationToken).Length != 0)
            return null;

        var shellMap = new int[source.Shells.Length];
        var shells = ImmutableArray.CreateBuilder<ShellRecord>(source.Shells.Length - replacements.Count);
        for (var index = 0; index < source.Shells.Length; index++)
        {
            if (replacements.ContainsKey(index))
                continue;
            shellMap[index] = shells.Count;
            var shell = source.Shells[index];
            shells.Add(materialFaces.TryGetValue(index, out var faces) ? shell with { Faces = [.. faces] } : shell);
        }
        var regions = source.Regions.ToBuilder();
        for (var index = 0; index < regions.Count; index++)
        {
            var uses = ImmutableArray.CreateBuilder<ShellUseRecord>();
            foreach (var use in regions[index].Shells)
                if (index == exterior && replacements.TryGetValue(use.Shell, out var newUses))
                {
                    foreach (var replacement in newUses)
                        uses.Add(replacement with { Shell = shellMap[replacement.Shell] });
                }
                else
                    uses.Add(use with { Shell = shellMap[use.Shell] });
            regions[index] = regions[index] with { Shells = uses.ToImmutable() };
        }
        return source with { Shells = shells.MoveToImmutable(), Regions = regions.MoveToImmutable() };

        bool IsSingleFaceShell(int shell) => listings[shell] == 1 && source.Shells[shell] is
            { Faces.IsEmpty: false, WireEdges.IsEmpty: true, Vertex: null };

        static int SideIndex(FaceUseRecord side, bool reverseShell) => 2 * side.Face + (side.IsReversed ^ reverseShell ? 1 : 0);
    }
}
