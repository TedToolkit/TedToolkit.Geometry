// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/sheet.rs and topology/face/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Reverses the primary normals of every face in the body's open shells.</summary>
    /// <returns>The turned sheet with the same spatial edge, vertex, face, and shell IDs.</returns>
    /// <remarks>Each turned face exchanges U and V and reverses its trim winding. Wire and vertex shells are skipped.</remarks>
    /// <exception cref="InvalidOperationException">The body contains a closed shell.</exception>
    public Brep ReverseSheetOrientation()
    {
        var sideShells = ReadFaceSideShells();
        var faces = new HashSet<BrepFaceId>();
        for (var i = 0; i < _shells.Length; i++)
        {
            if (_shells[i].Faces.IsEmpty)
                continue;
            EnsureOpenFaceShell(new(i), sideShells);
            foreach (var use in _shells[i].Faces)
                faces.Add(use.Face);
        }
        return ReverseSheetFaces(faces);
    }

    /// <summary>Reverses the primary normals of the faces in one open shell.</summary>
    /// <param name="shell">The shell in this snapshot.</param>
    /// <returns>The turned sheet with the same topology IDs.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The shell ID is outside the snapshot.</exception>
    /// <exception cref="InvalidOperationException">The shell has no faces or separates two shells.</exception>
    public Brep ReverseShellOrientation(BrepShellId shell)
    {
        if ((uint)shell.Index >= _shells.Length)
            throw new ArgumentOutOfRangeException(nameof(shell));
        EnsureOpenFaceShell(shell, ReadFaceSideShells());
        return ReverseSheetFaces(_shells[shell.Index].Faces.ToArray().Select(use => use.Face).ToHashSet());
    }

    /// <summary>Reverses the primary normal of a face belonging to a single open shell.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <returns>The snapshot with the selected face turned over.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="InvalidOperationException">The face separates two shells or belongs to none.</exception>
    public Brep ReverseSheetFaceOrientation(BrepFaceId face)
    {
        if ((uint)face.Index >= _faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        var sideShells = ReadFaceSideShells();
        var (a, b) = (sideShells[2 * face.Index], sideShells[2 * face.Index + 1]);
        if (a < 0 && b < 0 || a >= 0 && b >= 0 && a != b)
            throw new InvalidOperationException("The face must belong to exactly one shell to be turned over.");
        return ReverseSheetFaces([face]);
    }

    private void EnsureOpenFaceShell(BrepShellId shell, int[] sideShells)
    {
        if (_shells[shell.Index].Faces.IsEmpty || ReadMatedShells(shell, sideShells).Any(mate => mate != shell))
            throw new InvalidOperationException("Turning over a shell requires an open shell of faces.");
    }

    private Brep ReverseSheetFaces(HashSet<BrepFaceId> faces)
    {
        if (faces.Count == 0)
            return this;
        var turned = BrepStitcher.FlipFaces(this, [.. faces], preserveSpatialSides: false);
        if (_authoredRadialUses is null)
            return turned;

        var walked = turned.WalkEdgeUses();
        var authored = (BrepEdgeUseReference[]?[])_authoredRadialUses.Clone();
        for (var i = 0; i < authored.Length; i++)
        {
            if (authored[i] is not { Length: > 0 } cycle || !cycle.Any(use => faces.Contains(use.Face)))
                continue;
            var mapped = Array.ConvertAll(cycle, use => faces.Contains(use.Face) ? ReverseUse(use) : use);
            var anchor = walked[i] is { Count: > 0 } visits ? Array.IndexOf(mapped, visits[0]) : -1;
            authored[i] = anchor switch
            {
                0 => mapped,
                > 0 => [.. mapped.AsSpan(anchor), .. mapped.AsSpan(0, anchor)],
                _ => null,
            };
        }
        return new(turned._vertices, turned._edges, turned._loops, turned._faces, turned._shells, turned._regions, authored,
            tolerance: Tolerance);

        BrepEdgeUseReference ReverseUse(BrepEdgeUseReference use)
        {
            var loop = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]);
            return use with { TrimIndex = loop.TrimCount - 1 - use.TrimIndex, IsUpper = !use.IsUpper };
        }
    }
}
