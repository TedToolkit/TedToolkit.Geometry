// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts open-shell face uses from solidcore-convert/src/brep.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    private static bool[]? FindImplicitOpenSheetSides(BrepRecord record, bool topologyValidated)
    {
        if (record.Faces.IsEmpty)
            return null;

        var shellUses = new int[record.Shells.Length];
        var enclosing = new bool[record.Shells.Length];
        foreach (var region in record.Regions)
        {
            for (var i = 0; i < region.Shells.Length; i++)
            {
                var shell = region.Shells[i].Shell;
                shellUses[shell]++;
                enclosing[shell] |= !region.IsExterior && i == 0;
            }
        }

        bool CanHoldBothSides(int index) => shellUses[index] == 1 && !enclosing[index] &&
            !record.Shells[index].Faces.IsEmpty && record.Shells[index].WireEdges.IsEmpty;

        if (!Enumerable.Range(0, record.Shells.Length).Any(CanHoldBothSides))
            return null;

        var faceOwners = new (int Shell, bool MultipleUses)[record.Faces.Length];
        for (var i = 0; i < record.Shells.Length; i++)
        {
            foreach (var face in record.Shells[i].Faces)
            {
                ref var owner = ref faceOwners[face.Face];
                if (owner.Shell == 0)
                    owner.Shell = i + 1;
                else
                    owner = (owner.Shell == i + 1 ? owner.Shell : -1, true);
            }
        }

        bool[]? implied = null;
        for (var i = 0; i < record.Shells.Length; i++)
        {
            if (!CanHoldBothSides(i))
                continue;

            foreach (var face in record.Shells[i].Faces)
            {
                var (owner, multipleUses) = faceOwners[face.Face];
                if (owner == i + 1 && !multipleUses)
                    (implied ??= new bool[record.Faces.Length])[face.Face] = true;
            }
        }

        if (implied is null || topologyValidated)
            return implied;

        // The incidence check distinguishes a once-listed open shell from a malformed closed shell.
        // Stray table entries do not change the side inferred by permissive import.
        try
        {
            record.ValidateTopologyForImplicitOpenSheetSides();
            return implied;
        }
        catch (ArgumentException)
        {
            return null;
        }
    }

    private static BrepFaceUse[] ReadShellFaceUses(ShellRecord shell, bool reverseShell, bool[]? implied)
    {
        var authored = shell.Faces.Select(face =>
            new BrepFaceUse(new(face.Face), reverseShell ^ face.IsReversed));
        if (implied is null)
            return authored.ToArray();

        return [.. authored, .. shell.Faces.Where(face => implied[face.Face]).Select(face =>
            new BrepFaceUse(new(face.Face), !(reverseShell ^ face.IsReversed)))];
    }
}
