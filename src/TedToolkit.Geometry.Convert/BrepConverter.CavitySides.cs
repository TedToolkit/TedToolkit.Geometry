// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/topology/brep/cavity_shells.rs. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    private static BrepShell[]? CorrectCavitySides(BrepRecord record, Brep body)
    {
        if (!record.Regions.Any(region => !region.IsExterior && !region.IsVoid && region.Shells.Length > 1))
            return null;

        // Follow the two sides of each face out from the infinite region.
        // A shell's place in its region's list does not establish containment.
        var outerShells = body.GetOuterShells();
        if (outerShells.IsEmpty)
            return null;
        var owners = new int[checked(2 * body.Faces.Length)];
        for (var i = 0; i < body.Shells.Length; i++)
            foreach (var side in body.Shells[i].Faces)
            {
                var slot = 2 * side.Face.Index + (side.IsReversed ? 1 : 0);
                owners[slot] = owners[slot] == 0 ? i + 1 : -1;
            }

        var exchange = new HashSet<BrepFaceId>();
        foreach (var (regionId, outer) in outerShells)
        {
            var region = body.GetRegion(regionId);
            if (region.IsVoid || region.Shells.Length <= 1)
                continue;
            var sign = ProvedSign(outer);
            if (sign == BrepVolumeSign.Undecided)
                continue;
            foreach (var inner in region.Shells)
            {
                if (inner == outer || ProvedSign(inner) != sign)
                    continue;
                foreach (var side in body.GetShell(inner).Faces)
                    exchange.Add(side.Face);
            }
        }
        if (exchange.Count == 0)
            return null;

        // A face use is stored as a (face, side) value in its shell. Exchange
        // the two occurrences in place, preserving every edge and radial cycle.
        var shells = body.Shells.ToArray();
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            BrepFaceUse[]? replacement = null;
            for (var j = 0; j < shell.Faces.Length; j++)
            {
                var use = shell.Faces[j];
                if (!exchange.Contains(use.Face))
                    continue;
                replacement ??= shell.Faces.ToArray();
                replacement[j] = use with { IsReversed = !use.IsReversed };
            }
            if (replacement is not null)
                shells[i] = new(shell.Region, replacement, shell.WireEdges.ToArray(), shell.Vertex, shell.AuthoredFaces.Length);
        }
        return shells;

        BrepVolumeSign ProvedSign(BrepShellId id)
        {
            var shell = body.GetShell(id);
            if (shell.Faces.IsEmpty || shell.Faces.Length != shell.AuthoredFaces.Length ||
                !shell.WireEdges.IsEmpty || shell.Vertex.HasValue)
                return BrepVolumeSign.Undecided;
            foreach (var use in shell.Faces)
            {
                var slot = 2 * use.Face.Index + (use.IsReversed ? 1 : 0);
                var peer = owners[slot ^ 1] - 1;
                if (owners[slot] != id.Index + 1 || peer < 0 || peer == id.Index ||
                    !body.GetRegion(body.Shells[peer].Region).IsVoid)
                    return BrepVolumeSign.Undecided;
            }

            // Only the shell being measured contributes to the proof. Use a
            // separate snapshot so trim recovery cannot affect the imported body.
            var region = record.Regions[shell.Region.Index];
            var position = body.GetRegion(shell.Region).Shells.IndexOf(id);
            try
            {
                var isolated = record.CopyShellAsMaterial(region.Shells[position]);
                return ReadUnorientedKernel(isolated, validateTopology: true).GetCertifiedVolumeSign();
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                return BrepVolumeSign.Undecided;
            }
        }
    }
}
